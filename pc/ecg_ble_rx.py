#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ESP32-H2 ECG/respiration BLE monitor. UI by default; --cli for a terminal.

CH2: configurable ADS rate (default 500 SPS), ECG, default high-pass 0.5 Hz.
CH1: raw ADS samples are always saved; default respiration processing uses FIR anti-alias filtering and 10:1 decimation.
BMI270: integrated 25 Hz raw accelerometer/gyroscope packets and 5 s temperature updates.
Optional per-channel low-pass and ECG notch have true enable/bypass switches.
Raw, high-pass-stage and final processed data are saved into ONE
local-time-named CSV per session under date/ beside this script.
"""
import argparse
import asyncio
from collections import deque
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import struct
import sys
import threading
import time

import ecg_control as ctl
from ecg_filters import FilterSettings
from ecg_signal import (Channel, FIRDecimator, PeakTracker, ECG_SPS, RESP_SPS, adc_usage,
                        LSB_CH1_UV, LSB_CH2_UV)

DEVICE_NAME = 'ECG-H2'
SVC_UUID = '6cec0000-106f-3e9a-214d-7b5ca1e30001'
CHAR_UUID = '6cec0000-106f-3e9a-214d-7b5ca1e30002'
CLOCK_UUID = '6cec0000-106f-3e9a-214d-7b5ca1e30004'
CLOCK_SYNC_INTERVAL = 300
DATA_V3_HEADER = struct.Struct('<IIBBBBIIQQH')
DATA_V3_POINT_BYTES = 8
RESP_DECIM = 10
RESP_FIR_TAPS = 201
BLOCK_BYTES = 33
STATUS_STRUCT = struct.Struct('<IIBBHIIiiiiHB')
STATUS_KEYS = ('sample_idx', 'device_ts_us', 'loff_or', 'loff_now', 'saturation_count',
               'dropped_total', 'bad_frames', 'ch1_min', 'ch1_max', 'ch2_min', 'ch2_max',
               'battery_mv', 'reason')
# type 0x05: sequence, device timestamp, BMI sensor time, status, flags,
# six raw signed-16 axes, and the latest temperature in centi-degrees C.
IMU_STRUCT = struct.Struct('<IIIBB6hh')
IMU_TIME_STRUCT = struct.Struct('<IQQIBB6hh')
IMU_KEYS = ('sequence', 'device_ts_us', 'sensor_time', 'status', 'flags',
            'acc_x_raw', 'acc_y_raw', 'acc_z_raw',
            'gyr_x_raw', 'gyr_y_raw', 'gyr_z_raw', 'temp_c100')
SELFTEST_TYPE = 0x06
SELFTEST_STRUCT = struct.Struct('<BIH7B')
STATUS_V2_STRUCT = struct.Struct('<BIH7BQQ5I4iHHBBIQBII')
STATUS_V2_EXTRA = ('device_ts_us', 'device_utc_us', 'drdy_total', 'dropped_total',
                   'spi_errors', 'invalid_frames', 'last_ads_status', 'ch1_min', 'ch1_max',
                   'ch2_min', 'ch2_max', 'saturation_count', 'ads_sps', 'loff_now', 'loff_or',
                   'last_anomaly_seq', 'last_anomaly_us', 'last_anomaly_kind',
                   'tx_queue_drops', 'tx_notify_failures')
SELFTEST_KEYS = ('version', 'ads_attempts', 'battery_mv', 'battery_init', 'battery_read',
                 'imu_init', 'imu_data', 'ads_init', 'ads_id', 'ads_stream')
CHECK_TEXT = ('待检查', '正常', '失败', '轮询正常（未收到 INT1）')
ADS_SELFTEST_TEXT = (
    '等待 / 正在配置', '配置完成，等待 0.5 s 后发 START', '已发 START，等待 DRDY',
    '未收到 DRDY（每 0.5 s 重发 START）', '收到 DRDY，但无有效帧（每 0.5 s 重试）',
    'START 发送失败（每 0.5 s 重试）', '正常：已收到 DRDY 和有效帧', '已手动停止',
    '初始化 / 寄存器校验 / ID 检查失败', 'DRDY 中断设置失败', 'ADS 任务创建失败',
)
SELFTEST_STALE_S = 6.0
SAVE_DIR = Path(sys.executable if getattr(sys, 'frozen', False) else __file__).resolve().parent / 'date'
DATA_STALE_S = 2.0
STATUS_STALE_S = 8.0
CSV_COLUMNS = ('record_type local_time sample_index sample_time_s seq device_ts_us device_utc_us ads_sps '
               'drdy_total spi_errors invalid_frames flags '
               'ch2_raw ch2_uV ch2_hp_uV ch2_filtered_uV ch2_filter_revision '
               'ch1_raw ch1_resp_input ch1_resp_sample_index ch1_resp_device_ts_us ch1_resp_device_utc_us '
               'ch1_avg_raw ch1_uV ch1_hp_uV ch1_filtered_uV ch1_filter_revision ch2_valid ch1_valid '
               'loff_now loff_or saturation_count dropped_total bad_frames '
               'ch1_min ch1_max ch2_min ch2_max battery_mv reason '
               'hr_bpm avg_hr_bpm rr_ms sdnn_ms rmssd_ms pnn50_pct nn_valid nn_rejected '
               'resp_bpm resp_period_s device_revision device_epoch '
               'imu_seq imu_device_ts_us imu_utc_us imu_sensor_time imu_status imu_flags '
               'imu_acc_x_raw imu_acc_y_raw imu_acc_z_raw imu_gyr_x_raw imu_gyr_y_raw imu_gyr_z_raw '
               'imu_acc_x_g imu_acc_y_g imu_acc_z_g imu_gyr_x_dps imu_gyr_y_dps imu_gyr_z_dps '
               'imu_temp_c100 imu_temp_c imu_source note ble_hex').split()


def local_now():
    return datetime.now().astimezone()


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc


def i24(data):
    return int.from_bytes(data, 'big', signed=True)


class Parser:
    """Incremental parser: notifications may split or coalesce any frame."""
    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0
        self.malformed = 0
        self.frames = 0

    def feed(self, chunk):
        self.buf.extend(chunk)
        out = []
        while True:
            start = self.buf.find(b'\xa5\x5a')
            if start < 0:
                self.buf[:] = self.buf[-1:] if self.buf[-1:] == b'\xa5' else b''
                break
            del self.buf[:start]
            if len(self.buf) < 4:
                break
            kind, size = self.buf[2:4]
            old_data = size >= (43 if kind == 1 else 51) and (size - (10 if kind == 1 else 18)) % BLOCK_BYTES == 0
            new_data = kind == 4 and size >= DATA_V3_HEADER.size + 8 and (size - DATA_V3_HEADER.size) % 8 == 0
            if ((kind in (1, 4) and not (old_data or new_data)) or
                    (kind == 2 and size != STATUS_STRUCT.size) or
                    (kind == 3 and size not in ctl.REPLY_SIZES) or
                    (kind == 5 and size not in (IMU_STRUCT.size, IMU_TIME_STRUCT.size)) or
                    (kind == SELFTEST_TYPE and size not in (SELFTEST_STRUCT.size, STATUS_V2_STRUCT.size))):
                self.malformed += 1
                del self.buf[:2]
                continue
            total = size + 6
            if len(self.buf) < total:
                break
            body = self.buf[2:4 + size]
            received = int.from_bytes(self.buf[4 + size:total], 'little')
            if crc16(body) != received:
                self.crc_errors += 1
                del self.buf[:2]
                continue
            out.append((kind, bytes(self.buf[4:4 + size])))
            self.frames += 1
            del self.buf[:total]
        return out


class SessionLog:
    """One lazy, exclusively-created file. Timestamps carry local UTC offset."""
    def __init__(self, directory=SAVE_DIR):
        self.directory = Path(directory)
        self.path = None
        self.file = None
        self.writer = None
        self.last_flush = 0.0

    def start(self, started, filter_configuration=None, device_configuration=None,
              respiration_configuration=None):
        if self.file is not None:
            return
        self.directory.mkdir(parents=True, exist_ok=True)
        stamp = started.strftime('%Y-%m-%d_%H-%M-%S_%f')[:-3]
        for suffix in range(10000):
            path = self.directory / (stamp + (f'_{suffix}' if suffix else '') + '.csv')
            try:
                self.file = path.open('x', encoding='utf-8-sig', newline='')
                self.path = path
                break
            except FileExistsError:
                continue
        else:
            raise OSError('Cannot create a unique session file')
        self.writer = csv.DictWriter(self.file, CSV_COLUMNS, extrasaction='ignore')
        self.writer.writeheader()
        self.write('SESSION', started, note={
            'device': DEVICE_NAME, 'default_ecg_sps': ECG_SPS, 'default_resp_sps': RESP_SPS,
            'schema_version': 6,
            'device_configuration': device_configuration,
            'respiration_processing': respiration_configuration,
            'imu': {'device': 'BMI270', 'accel_odr_hz': 25, 'accel_range_g': 2,
                    'gyro_odr_hz': 25, 'gyro_range_dps': 2000,
                    'int1_gpio': 10, 'i2c_sda_gpio': 12, 'i2c_scl_gpio': 14,
                    'packet_type': 5},
            'filters': filter_configuration or {
                name: {'revision': 0, 'settings': FilterSettings.defaults(name).to_dict()}
                for name in ('ecg', 'resp')},
            'filter_order': 'high-pass -> notch -> low-pass', 'filter_order_per_stage': 2,
            'vref_V': 2.42,
            'ch1_gain': device_configuration['ch1_gain'] if device_configuration else 4,
            'ch2_gain': device_configuration['ch2_gain'] if device_configuration else 6,
            'ch1_transport': 'raw each edge for v3; raw is always saved; default respiration uses causal FIR anti-alias then decimates 10:1',
            'device_utc_us': 'Unix UTC microseconds; blank before synchronization or for legacy firmware',
            'sample_clock_hz': 'see ads_sps per timed sample; legacy stream uses 500 Hz',
            'local_time': 'PC receive time, not device capture time',
            'battery_gpio': 2, 'battery_divider': '13k upper / 15k lower; Vbat=Vadc*28/15',
            'analysis': 'experimental peaks and 60 s time-domain HRV, not a diagnosis',
        })
        self.flush(force=True)

    def write(self, record_type, timestamp=None, **values):
        if self.writer is None:
            return
        row = {'record_type': record_type, 'local_time': (timestamp or local_now()).isoformat(timespec='milliseconds')}
        for key, value in values.items():
            if isinstance(value, float):
                value = round(value, 6) if math.isfinite(value) else ''
            elif isinstance(value, (dict, list)):
                value = json.dumps(value, ensure_ascii=False, separators=(',', ':'))
            row[key] = value
        self.writer.writerow(row)

    def flush(self, force=False):
        now = time.monotonic()
        if self.file is not None and (force or now - self.last_flush >= 1):
            self.file.flush()
            self.last_flush = now

    def close(self, totals):
        if self.file is not None:
            try:
                self.write('END', note=totals)
                self.flush(force=True)
            finally:
                self.file.close()
                self.file = self.writer = None


def electrode_states(status, fresh, flags=0, loff_sens=0x00, rld_sens=0xAC):
    states = {}
    for name, bit in (('IN1P', 1), ('IN1N', 2), ('IN2P', 4), ('IN2N', 8), ('RLD', 16)):
        enabled = bool(loff_sens & bit) if name != 'RLD' else bool(rld_sens & 0x10)
        if not enabled:
            states[name] = ('未启用检测', '#8292a7')
        elif not fresh or status is None:
            states[name] = ('未知 / 状态过期', '#8292a7')
        elif status['loff_now'] & bit:
            states[name] = ('脱落', '#fb7185')
        elif status['loff_or'] & bit or (name in ('IN2P', 'IN2N') and flags & 1):
            states[name] = ('已连接 / 窗口内脱落', '#fbbf24')
        else:
            states[name] = ('已连接', '#34d399')
    return states


def number(value, digits=0, suffix=''):
    if value is None or not math.isfinite(value):
        return '--'
    return f'{value:.{digits}f}{suffix}'

def selftest_lines(snapshot):
    state = snapshot['selftest']
    if not snapshot['connected']:
        return ['未连接']
    if state is None:
        return ['等待设备自检（旧固件可能不支持）']
    if not snapshot['selftest_fresh']:
        return ['自检状态已过期，等待设备更新']
    check = CHECK_TEXT.__getitem__
    device_id = f'0x{state["ads_id"]:02X}' if state['ads_id'] else '--'
    voltage = f' {state["battery_mv"] / 1000:.3f} V' if state['battery_mv'] != 0xFFFF else ''
    lines = [
        f'电池 ADC：{check(state["battery_init"])} / 读取：{check(state["battery_read"])}{voltage}',
        f'BMI270：{check(state["imu_init"])} / 六轴：{check(state["imu_data"])}',
        f'ADS 初始化：{check(state["ads_init"])} / ID：{device_id}',
        f'ADS：{ADS_SELFTEST_TEXT[state["ads_stream"]]}（START 尝试 {state["ads_attempts"]} 次）',
    ]
    if state['version'] == 2:
        lines.append(f'DRDY {state["drdy_total"]} / 漏读 {state["dropped_total"]} / '
                     f'SPI 错误 {state["spi_errors"]} / 格式错 {state["invalid_frames"]}')
        lines.append(f'发送丢帧 {state["tx_queue_drops"]} / 通知提交失败 {state["tx_notify_failures"]}')
        anomaly = {1: 'SPI', 2: '格式', 3: '读取重叠'}.get(state['last_anomaly_kind'])
        if anomaly:
            lines.append(f'最近异常：{anomaly} · DRDY #{state["last_anomaly_seq"]} · '
                         f'{state["last_anomaly_us"]} µs')
        sync = snapshot['clock_sync']
        lines.append(f'BLE 授时 RTT {sync["rtt_us"] / 1000:.1f} ms' if sync
                     else ('设备已授时' if state['device_utc_us'] else 'UTC 未授时'))
    return lines


class Sink:
    """Worker acquires data; locked UI reads and filter updates serialize with it."""
    def __init__(self, directory=SAVE_DIR, filter_settings=None):
        self.lock = threading.RLock()
        self.log = SessionLog(directory)
        self.parser = Parser()
        settings = filter_settings or {}
        ecg_settings = settings.get('ecg', FilterSettings.defaults('ecg'))
        resp_settings = settings.get('resp', FilterSettings.defaults('resp'))
        if resp_settings.notch_enabled:
            raise ValueError('呼吸通道不提供工频陷波')
        self.ecg = Channel(ECG_SPS, 0.5, settings=ecg_settings)
        self.resp = Channel(RESP_SPS, 0.05, settings=resp_settings)
        self.ecg.lsb_uv, self.resp.lsb_uv = LSB_CH2_UV, LSB_CH1_UV
        self.resp_full_rate = False
        self.resp_fir = FIRDecimator(RESP_DECIM, RESP_FIR_TAPS)
        self.timed_stream_seen = False
        self.control_supported = self.control_known = self.control_busy = False
        self.control_message = '等待连接；远程 ADS 控制需要新固件。'
        self.device_state = self.device_revision = self.device_epoch = None
        self.device_registers = dict(ctl.DEFAULT_REGISTERS)
        self.stream_config_known = True  # legacy firmware uses fixed defaults
        self.unannounced_config = None
        self.r_tracker = PeakTracker('ecg')
        self.b_tracker = PeakTracker('resp')
        self.connection = '准备连接'
        self.connected = False
        self.error = None
        self.next_seq = None
        self.next_edge = None
        self.missing_edges = 0
        self.device_time_gaps = 0
        self.device_pause_us = 0
        self.last_timed_mono_us = None
        self.last_timed_rate = None
        self.timed_config_mismatch = None
        self.clock_sync = None
        self.origin_us = None
        self.timed_config = None
        self.timeline_block = None
        self.origin = None
        self.lost_blocks = self.blocks = self.samples = self.notifications = 0
        self.last_data_at = self.last_status_at = None
        self.last_status = None
        self.last_selftest = self.last_selftest_at = None
        self.last_flags = 0
        self.last_device_ts = None
        self.last_imu = None
        self.last_imu_at = None
        self.imu_samples = self.imu_lost_packets = 0
        self.last_analysis = -math.inf
        self.pending = deque(maxlen=128)
        self.closed = False

    def device_configuration(self):
        with self.lock:
            return {'known': self.control_known, 'state': self.device_state,
                    'revision': self.device_revision, 'epoch': self.device_epoch,
                    'rate_control': self.control_known and 1 in self.device_registers,
                    'registers': {ctl.BY_ADDRESS[a].name: v for a, v in self.device_registers.items()},
                    'ch1_gain': ctl.channel_gain(self.device_registers, 4),
                    'ch2_gain': ctl.channel_gain(self.device_registers, 5)}

    def set_control_support(self, supported):
        with self.lock:
            self.control_supported = supported
            self.control_message = '正在读取 ADS 状态…' if supported else '设备无控制特征；旧固件仅支持接收。'
            if supported and not self.control_known:
                self.stream_config_known = False
                self.ecg.lsb_uv = self.resp.lsb_uv = math.nan

    def _record_control_event(self, kind, note):
        if self.closed:
            return
        if self.log.path is None:
            self.pending.append((local_now(), kind, {'note': note}))
        else:
            self.log.write(kind, note=note)

    def set_control_message(self, text, busy=None):
        with self.lock:
            self.control_message = text
            if busy is not None:
                self.control_busy = busy
            self._record_control_event('COMMAND_RESULT', {'message': text})
            self.log.flush()

    def command_sent(self, opcode, request_id, registers):
        with self.lock:
            self.control_message = f'{ctl.OP_NAMES[opcode]}：已发送，等待 ADS 执行确认…'
            self.control_busy = True
            self._record_control_event('COMMAND', {'opcode': opcode, 'request_id': request_id,
                                           'registers': {ctl.BY_ADDRESS[a].name: v for a, v in registers.items()}})
            self.log.flush()

    def control(self, payload, timestamp=None):
        try:
            reply = ctl.decode_reply(payload)
        except ValueError:
            self.parser.malformed += 1
            return None
        with self.lock:
            changed = (not self.control_known or self.device_state != reply['state'] or
                       self.device_revision != reply['revision'] or self.device_epoch != reply['epoch'] or
                       self.device_registers != reply['registers'] or not self.stream_config_known)
            self.device_state, self.device_revision, self.device_epoch = reply['state'], reply['revision'], reply['epoch']
            self.device_registers = dict(reply['registers'])
            self.control_known = self.stream_config_known = True
            self.unannounced_config = None
            self.ecg.lsb_uv = 2.42e6 / (ctl.channel_gain(self.device_registers, 5) * (1 << 23))
            self.resp.lsb_uv = 2.42e6 / (ctl.channel_gain(self.device_registers, 4) * (1 << 23))
            if changed:
                self._break()
                self.r_tracker.restart()
                self.b_tracker.restart()
                self.last_data_at = self.last_status_at = None
                self.last_status = None
                self.last_analysis = -math.inf
            if not self.control_busy:
                self.control_message = f"ADS {ctl.STATE_NAMES[self.device_state]} · 配置版本 {self.device_revision}"
            timestamp = timestamp or local_now()
            self._start(timestamp)
            self.log.write('DEVICE', timestamp, device_revision=self.device_revision, device_epoch=self.device_epoch,
                           note={**reply, 'registers': self.device_configuration()['registers']})
            self.log.flush()
            return reply

    def filter_configuration(self):
        with self.lock:
            return {name: {'revision': channel.filter_revision,
                           'settings': channel.filter.settings.to_dict()}
                    for name, channel in (('ecg', self.ecg), ('resp', self.resp))}

    def respiration_configuration(self):
        if self.resp_full_rate:
            return {'mode': 'full_rate_debug', 'ads_sps': self.ecg.clock_rate,
                    'resp_sps': self.resp.fs, 'decimation': 1, 'fir_taps': 0,
                    'group_delay_ms': 0}
        return {'mode': 'fir_antialias_decimate', 'ads_sps': self.ecg.clock_rate,
                'resp_sps': self.resp.fs, 'decimation': RESP_DECIM,
                'fir_taps': RESP_FIR_TAPS,
                'cutoff_hz': self.ecg.clock_rate * 0.4 / RESP_DECIM,
                'group_delay_ms': round(self.resp_fir.delay_samples * 1000 / self.ecg.clock_rate, 3)}

    def configure_resp_mode(self, full_rate):
        with self.lock:
            full_rate = bool(full_rate)
            if full_rate and not self.timed_stream_seen:
                raise ValueError('全速呼吸调试需要支持 v3 原始逐点数据的新固件')
            if full_rate == self.resp_full_rate:
                return False
            rate = self.ecg.clock_rate
            old = self.resp
            settings = old.filter.settings
            fs = rate if full_rate else rate / RESP_DECIM
            try:
                settings.validate(fs)
            except ValueError:
                settings = FilterSettings.defaults('resp')
            self.resp_full_rate = full_rate
            self.resp = Channel(fs, settings.hp_hz, settings=settings, clock_rate=rate)
            self.resp.lsb_uv = old.lsb_uv
            self.resp.filter_revision = old.filter_revision + 1
            self.resp_fir.reset()
            self.resp.interrupt()
            self.b_tracker.restart()
            self.last_analysis = -math.inf
            configuration = self.respiration_configuration()
            self.log.write('RESP_MODE', ads_sps=rate,
                           note={**configuration, 'filters': self.filter_configuration()})
            self.log.flush(force=True)
            return True

    def get_filter_settings(self):
        with self.lock:
            return {'ecg': self.ecg.filter.settings, 'resp': self.resp.filter.settings}

    def configure_filters(self, ecg=None, resp=None):
        with self.lock:
            proposed = {'ecg': ecg or self.ecg.filter.settings,
                        'resp': resp or self.resp.filter.settings}
            # Validate the full transaction before modifying either channel.
            proposed['ecg'].validate(self.ecg.fs)
            proposed['resp'].validate(self.resp.fs)
            if proposed['resp'].notch_enabled:
                raise ValueError('呼吸通道不提供工频陷波')
            changes = []
            for name, channel, tracker in (('ecg', self.ecg, self.r_tracker),
                                            ('resp', self.resp, self.b_tracker)):
                if channel.configure(proposed[name]):
                    tracker.restart()
                    changes.append(name)
                    self.log.write('FILTER', note={
                        'channel': name, 'revision': channel.filter_revision,
                        'settings': channel.filter.settings.to_dict(),
                        'previous_last_sample_index': channel.last_index,
                        'applies_to': 'subsequently received samples',
                        'analysis_window_reset': True})
            if changes:
                self.last_analysis = -math.inf
                self.log.flush(force=True)
            return changes

    def set_connection(self, text, connected=False, error=None):
        with self.lock:
            if connected != self.connected:
                self.last_selftest = self.last_selftest_at = None
                self.last_status_at = None
                self.last_imu = self.last_imu_at = None
                self.next_edge = None
                self.clock_sync = None
                self.parser.buf.clear()
            self.connection, self.connected, self.error = text, connected, error
            self.log.write('LINK', note={'state': text, 'connected': connected, 'error': error})
            if not connected:
                self.ecg.interrupt()
                self.resp.interrupt()
            self.log.flush(force=True)

    def _start(self, timestamp):
        if self.log.path is None:
            self.log.start(timestamp, self.filter_configuration(), self.device_configuration(),
                           self.respiration_configuration())
            self.log.write('LINK', timestamp, note={'state': self.connection, 'connected': self.connected})
            for when, kind, values in self.pending:
                self.log.write(kind, when, **values)
            self.pending.clear()

    def notification(self, chunk):
        timestamp = local_now()
        with self.lock:
            if self.closed:
                return
            self.notifications += 1
            chunk = bytes(chunk)
            if self.log.path is None:
                self.pending.append((timestamp, 'BLE', {'ble_hex': chunk.hex()}))
            else:
                self.log.write('BLE', timestamp, ble_hex=chunk.hex())
            replies = []
            for kind, payload in self.parser.feed(chunk):
                if kind == 4 and len(payload) >= DATA_V3_HEADER.size and payload[8:10] == b'\x03\x00':
                    self.timed_data(payload, timestamp)
                elif kind in (1, 4):
                    self.data(payload, timestamp, extended=kind == 4)
                elif kind == 2:
                    self.status(payload, timestamp)
                elif kind == 3:
                    reply = self.control(payload, timestamp)
                    if reply is not None:
                        replies.append(reply)
                elif kind == 5:
                    self.imu(payload, timestamp)
                elif kind == SELFTEST_TYPE:
                    self.selftest(payload, timestamp)
            self.log.flush()
            return replies

    def selftest(self, payload, timestamp):
        combined = len(payload) == STATUS_V2_STRUCT.size
        if combined:
            state = dict(zip(SELFTEST_KEYS + STATUS_V2_EXTRA, STATUS_V2_STRUCT.unpack(payload)))
        else:
            state = dict(zip(SELFTEST_KEYS, SELFTEST_STRUCT.unpack(payload)))
        if (state['version'] != (2 if combined else 1) or
                any(state[key] >= len(CHECK_TEXT)
                    for key in ('battery_init', 'battery_read', 'imu_init', 'imu_data', 'ads_init')) or
                state['ads_stream'] >= len(ADS_SELFTEST_TEXT)):
            self.parser.malformed += 1
            return
        changed = state != self.last_selftest
        self.last_selftest, self.last_selftest_at = state, time.monotonic()
        if combined:
            state['device_utc_us'] = state['device_utc_us'] or None
            state['bad_frames'] = state['spi_errors'] + state['invalid_frames']
            self.last_status = state
            self.last_status_at = self.last_selftest_at
            self._start(timestamp)
            self.log.write('STATUS', timestamp, **state, note=state)
            if state['ads_stream'] != 6 and self.device_state == ctl.RUNNING:
                self._break()
        elif changed:
            self._start(timestamp)
            self.log.write('SELFTEST', timestamp, battery_mv=state['battery_mv'], note=state)

    def _break(self):
        self.ecg.interrupt()
        self.resp.interrupt()
        self.resp_fir.reset()

    def _sample_time(self, index):
        return (index - self.origin) / ECG_SPS if self.origin is not None else None

    def set_clock_sync(self, sync):
        with self.lock:
            self.clock_sync = sync
            self._record_control_event('CLOCK_SYNC', sync)

    def _set_stream_rate(self, rate):
        if rate == self.ecg.clock_rate:
            return
        resp_fs = rate if self.resp_full_rate else rate / RESP_DECIM
        for name, fs in (('ecg', rate), ('resp', resp_fs)):
            old = getattr(self, name)
            settings = old.filter.settings
            try:
                settings.validate(fs)
            except ValueError:
                settings = FilterSettings.defaults(name)
            new = Channel(fs, settings.hp_hz, settings=settings, clock_rate=rate)
            new.lsb_uv, new.filter_revision = old.lsb_uv, old.filter_revision + 1
            setattr(self, name, new)
        self.resp_fir.reset()
        self._break()
        self.r_tracker.restart()
        self.b_tracker.restart()
        self.log.write('RATE', ads_sps=rate, note={**self.respiration_configuration(),
                       'filters': self.filter_configuration()})

    def timed_data(self, payload, timestamp):
        seq, _, version, _, count, flags, revision, epoch, mono, utc, rate = DATA_V3_HEADER.unpack_from(payload)
        if (version != 3 or rate not in ctl.SAMPLE_RATES or not 1 <= count <= 27 or
                len(payload) != DATA_V3_HEADER.size + count * DATA_V3_POINT_BYTES):
            self.parser.malformed += 1
            return
        offsets = tuple(struct.unpack_from('<H', payload, DATA_V3_HEADER.size + i * DATA_V3_POINT_BYTES)[0]
                        for i in range(count))
        if offsets[0] != 0 or any(a >= b for a, b in zip(offsets, offsets[1:])):
            self.parser.malformed += 1
            return
        self._start(timestamp)
        self.timed_stream_seen = True
        if self.next_edge is None:
            self.edge_index = seq
        else:
            gap = (seq - self.next_edge) & 0xFFFFFFFF
            if gap >= 0x80000000:
                self.log.write('GAP', timestamp, seq=seq, note='duplicate/out-of-order DRDY frame')
                return
            if gap:
                self.missing_edges += gap
                self.edge_index += gap
                self._break()
                self.log.write('GAP', timestamp, seq=seq, device_ts_us=mono,
                               note={'missing_drdy_sequences': gap, 'expected_seq': self.next_edge})
            elif self.last_timed_mono_us is not None:
                expected_us = round(1_000_000 / (self.last_timed_rate or rate))
                elapsed_us = mono - self.last_timed_mono_us
                if elapsed_us <= 0 or elapsed_us > max(expected_us * 3, 20_000):
                    pause_us = max(0, elapsed_us - expected_us)
                    self.device_time_gaps += 1
                    self.device_pause_us += pause_us
                    self._break()
                    self.log.write('GAP', timestamp, seq=seq, sample_index=self.edge_index,
                                   device_ts_us=mono,
                                   note={'device_time_gap_us': pause_us,
                                         'elapsed_us': elapsed_us,
                                         'expected_sample_us': expected_us,
                                         'reason': ('device_clock_regression' if elapsed_us <= 0
                                                    else 'acquisition_pause_without_sequence_gap')})
        self.next_edge = (seq + count) & 0xFFFFFFFF
        self._set_stream_rate(rate)
        if self.timed_config != (revision, epoch):
            self.timed_config = (revision, epoch)
            self._break()
            self.r_tracker.restart()
            self.b_tracker.restart()
        if self.origin_us is None:
            self.origin_us = mono
        known = (self.control_known and (revision, epoch) == (self.device_revision, self.device_epoch)
                 and self.device_state not in ctl.NOT_RUNNING)
        stream_config = (revision, epoch)
        expected_config = (self.device_revision, self.device_epoch)
        if self.control_known and stream_config != expected_config:
            if self.timed_config_mismatch != stream_config:
                self.log.write('CONFIG_MISMATCH', timestamp,
                               device_revision=revision, device_epoch=epoch,
                               note={'stream_configuration': stream_config,
                                     'control_configuration': expected_config,
                                     'raw_samples_saved': True,
                                     'derived_values_suppressed': True})
                self.timed_config_mismatch = stream_config
            self.control_message = (f'配置不一致：数据 epoch {epoch}，读取到 epoch '
                                    f'{self.device_epoch}；原始数据保留，派生数据暂停')
        elif known:
            self.timed_config_mismatch = None
        if not known:
            self._break()
        ecg_ok = known and not flags & 0x0B and self.device_registers[5] & 0x8F == 0
        resp_ok = (known and not flags & 0x0E and self.device_registers[4] & 0x8F == 0
                   and self.device_registers[9] & 0xC0 == 0xC0)
        lsb1 = self.resp.lsb_uv if known else math.nan
        lsb2 = self.ecg.lsb_uv if known else math.nan
        for i, delta in enumerate(offsets):
            pos = DATA_V3_HEADER.size + i * DATA_V3_POINT_BYTES + 2
            ch1, ch2 = i24(payload[pos:pos + 3]), i24(payload[pos + 3:pos + 6])
            index = self.edge_index + i
            mono_i, utc_i = mono + delta, (utc + delta if utc else None)
            e = self.ecg.add(index, ch2, ecg_ok, mono_i, utc_i)
            row = dict(sample_index=index, sample_time_s=(mono_i - self.origin_us) / 1e6,
                       seq=(seq + i) & 0xFFFFFFFF, device_ts_us=mono_i, device_utc_us=utc_i,
                       ads_sps=rate, flags=flags, device_revision=revision, device_epoch=epoch,
                       ch2_raw=ch2, ch2_uV=ch2 * lsb2, ch2_hp_uV=e.hp * lsb2,
                       ch2_filtered_uV=e.processed * lsb2, ch2_filter_revision=e.filter_revision,
                       ch2_valid=int(e.valid), ch1_raw=ch1, ch1_uV=ch1 * lsb1)
            if self.resp_full_rate:
                r = self.resp.add(index, ch1, resp_ok, mono_i, utc_i)
                row.update(ch1_resp_input=ch1, ch1_resp_sample_index=index,
                           ch1_resp_device_ts_us=mono_i, ch1_resp_device_utc_us=utc_i,
                           ch1_hp_uV=r.hp * lsb1,
                           ch1_filtered_uV=r.processed * lsb1,
                           ch1_filter_revision=r.filter_revision, ch1_valid=int(r.valid))
                self.blocks += 1
            else:
                decimated = self.resp_fir.process(index, ch1, resp_ok)
                if decimated is not None:
                    resp_index, resp_raw = decimated
                    delay_us = round(self.resp_fir.delay_samples * 1_000_000 / rate)
                    resp_mono = mono_i - delay_us
                    resp_utc = utc_i - delay_us if utc_i else None
                    r = self.resp.add(resp_index, resp_raw, True, resp_mono, resp_utc)
                    row.update(ch1_resp_input=resp_raw, ch1_resp_sample_index=resp_index,
                               ch1_resp_device_ts_us=resp_mono,
                               ch1_resp_device_utc_us=resp_utc,
                               ch1_hp_uV=r.hp * lsb1,
                               ch1_filtered_uV=r.processed * lsb1,
                               ch1_filter_revision=r.filter_revision, ch1_valid=int(r.valid))
                    self.blocks += 1
            self.log.write('SAMPLE', timestamp, **row)
        self.last_timed_mono_us = mono + offsets[-1]
        self.last_timed_rate = rate
        self.edge_index += count
        self.samples += count
        self.last_flags = flags
        self.last_data_at = time.monotonic()
        self.analyze(timestamp)

    def data(self, payload, timestamp=None, extended=False):
        timestamp = timestamp or local_now()
        header_size = 18 if extended else 10
        if len(payload) < header_size:
            self.parser.malformed += 1
            return
        seq, device_ts, flags, nblk = struct.unpack_from('<IIBB', payload)
        if not 1 <= nblk <= 7 or len(payload) != header_size + nblk * BLOCK_BYTES:
            self.parser.malformed += 1
            return
        with self.lock:
            if self.closed:
                return
            if extended:
                wire_revision, wire_epoch = struct.unpack_from('<II', payload, 10)
                if not self.control_known or (wire_revision, wire_epoch) != (self.device_revision, self.device_epoch):
                    if self.unannounced_config != (wire_revision, wire_epoch):
                        self._break()
                        self.r_tracker.restart()
                        self.b_tracker.restart()
                    self.unannounced_config = (wire_revision, wire_epoch)
                    self.stream_config_known = False
                    self.ecg.lsb_uv = self.resp.lsb_uv = math.nan
                    self.control_message = '收到未确认配置的数据；保留原始值，等待设备配置同步。'
            else:
                wire_revision, wire_epoch = self.device_revision, self.device_epoch
            self._start(timestamp)
            if self.next_seq is None:
                base = seq
                self.origin = base * RESP_DECIM
            else:
                gap = (seq - self.next_seq) & 0xFFFFFFFF
                base = self.timeline_block
                if gap:
                    if gap >= 0x80000000 and not (seq < 1000 and device_ts < (self.last_device_ts or 0)):
                        self.log.write('GAP', timestamp, seq=seq, note='duplicate/out-of-order DATA discarded')
                        return
                    self._break()
                    if gap <= 1000000:
                        self.lost_blocks += gap
                        base += gap
                        note = {'missing_blocks': gap, 'expected_seq': self.next_seq}
                    else:
                        base += 1
                        note = {'device_sequence_reset': True, 'expected_seq': self.next_seq,
                                'wire_seq': seq, 'gap_not_counted_as_billions': True}
                    self.log.write('GAP', timestamp, seq=seq, sample_index=base * RESP_DECIM,
                                   sample_time_s=self._sample_time(base * RESP_DECIM), note=note)
            self.next_seq = (seq + nblk) & 0xFFFFFFFF
            self.timeline_block = base + nblk
            self.last_flags, self.last_device_ts = flags, device_ts
            self.last_data_at = time.monotonic()
            # Filled samples are indistinguishable inside the flagged packet.
            # Conservatively exclude the whole packet from both detectors.
            source_ok = self.stream_config_known and self.device_state not in ctl.NOT_RUNNING
            ecg_ok = source_ok and not flags & 0x0B and self.device_registers[5] & 0x8F == 0
            resp_ok = source_ok and not flags & 0x0E and self.device_registers[4] & 0x8F == 0
            if self.control_known and self.device_registers[9] & 0xC0 != 0xC0:
                resp_ok = False
            if self.last_status is not None:
                loff = self.last_status['loff_now'] & self.device_registers[7]
                if loff & 0x0C: ecg_ok = False
                if loff & 0x03: resp_ok = False
                if self.device_registers[6] & 0x10 and self.last_status['loff_now'] & 0x10:
                    ecg_ok = resp_ok = False
            for block_no in range(nblk):
                offset = header_size + block_no * BLOCK_BYTES
                raw_ch1 = i24(payload[offset + 30:offset + 33])
                for sample_no in range(RESP_DECIM):
                    index = (base + block_no) * RESP_DECIM + sample_no
                    raw_ch2 = i24(payload[offset + sample_no * 3:offset + sample_no * 3 + 3])
                    e = self.ecg.add(index, raw_ch2, ecg_ok)
                    row = {'sample_index': index, 'sample_time_s': self._sample_time(index),
                           'seq': (seq + block_no) & 0xFFFFFFFF, 'device_ts_us': device_ts,
                           'flags': flags, 'device_revision': wire_revision, 'device_epoch': wire_epoch,
                           'ch2_raw': raw_ch2, 'ch2_uV': raw_ch2 * e.lsb_uv,
                           'ch2_hp_uV': e.hp * e.lsb_uv, 'ch2_filtered_uV': e.processed * e.lsb_uv,
                           'ch2_filter_revision': e.filter_revision, 'ch2_valid': int(e.valid)}
                    if sample_no == RESP_DECIM - 1:
                        r = self.resp.add(index, raw_ch1, resp_ok)
                        row.update(ch1_raw=raw_ch1, ch1_resp_input=raw_ch1,
                                   ch1_resp_sample_index=index,
                                   ch1_resp_device_ts_us=device_ts,
                                   ch1_uV=raw_ch1 * r.lsb_uv,
                                   ch1_hp_uV=r.hp * r.lsb_uv, ch1_filtered_uV=r.processed * r.lsb_uv,
                                   ch1_filter_revision=r.filter_revision, ch1_valid=int(r.valid))
                    self.log.write('SAMPLE', timestamp, **row)
            self.blocks += nblk
            self.samples += nblk * RESP_DECIM
            self.analyze(timestamp)
            self.log.flush()

    def status(self, payload, timestamp=None):
        timestamp = timestamp or local_now()
        if len(payload) != STATUS_STRUCT.size:
            self.parser.malformed += 1
            return
        with self.lock:
            if self.closed:
                return
            self._start(timestamp)
            status = dict(zip(STATUS_KEYS, STATUS_STRUCT.unpack(payload)))
            self.last_status = status
            self.last_status_at = time.monotonic()
            self.log.write('STATUS', timestamp, sample_index=status['sample_idx'], **status,
                           note={'battery_available': status['battery_mv'] != 0xFFFF})
            if status['reason'] == 2:
                self._break()
            else:
                loff = status['loff_now'] & self.device_registers[7]
                if loff & 0x0C: self.ecg.interrupt()
                if loff & 0x03: self.resp.interrupt()
                if self.device_registers[6] & 0x10 and status['loff_now'] & 0x10:
                    self._break()
            self.log.flush()

    def imu(self, payload, timestamp=None):
        timestamp = timestamp or local_now()
        if len(payload) == IMU_TIME_STRUCT.size:
            seq, mono, utc, *rest = IMU_TIME_STRUCT.unpack(payload)
            values = dict(zip(IMU_KEYS, (seq, mono, *rest)))
        elif len(payload) == IMU_STRUCT.size:
            values = dict(zip(IMU_KEYS, IMU_STRUCT.unpack(payload)))
            utc = 0
        else:
            self.parser.malformed += 1
            return
        flags = values['flags']
        temp_valid = bool(flags & 0x02) and values['temp_c100'] != -32768
        sample = {
            **values,
            'utc_us': utc or None,
            'temp_valid': temp_valid,
            'temp_c': values['temp_c100'] / 100.0 if temp_valid else None,
            'source': 'IRQ' if flags & 0x01 else 'POLL',
            'acc_g': tuple(v * 2.0 / 32768.0 for v in
                           (values['acc_x_raw'], values['acc_y_raw'], values['acc_z_raw'])),
            'gyr_dps': tuple(v * 2000.0 / 32768.0 for v in
                             (values['gyr_x_raw'], values['gyr_y_raw'], values['gyr_z_raw'])),
        }
        with self.lock:
            if self.closed:
                return
            self._start(timestamp)
            if self.last_imu is not None:
                expected = (self.last_imu['sequence'] + 1) & 0xFFFFFFFF
                gap = (sample['sequence'] - expected) & 0xFFFFFFFF
                if gap:
                    if gap <= 1000000:
                        self.imu_lost_packets += gap
                        note = {'stream': 'IMU', 'missing_packets': gap, 'expected_seq': expected}
                    elif (sample['sequence'] < 1000 and
                          sample['device_ts_us'] < self.last_imu['device_ts_us']):
                        note = {'stream': 'IMU', 'device_sequence_reset': True, 'expected_seq': expected}
                    else:
                        self.log.write('GAP', timestamp, imu_seq=sample['sequence'],
                                       note={'stream': 'IMU', 'duplicate_or_out_of_order': True})
                        return
                    self.log.write('GAP', timestamp, imu_seq=sample['sequence'], note=note)
            self.last_imu = sample
            self.last_imu_at = time.monotonic()
            self.imu_samples += 1
            self.log.write('IMU', timestamp,
                           imu_seq=values['sequence'],
                           imu_device_ts_us=values['device_ts_us'],
                           imu_utc_us=utc or None,
                           imu_sensor_time=values['sensor_time'],
                           imu_status=values['status'], imu_flags=values['flags'],
                           imu_acc_x_raw=values['acc_x_raw'],
                           imu_acc_y_raw=values['acc_y_raw'],
                           imu_acc_z_raw=values['acc_z_raw'],
                           imu_gyr_x_raw=values['gyr_x_raw'],
                           imu_gyr_y_raw=values['gyr_y_raw'],
                           imu_gyr_z_raw=values['gyr_z_raw'],
                           imu_acc_x_g=sample['acc_g'][0],
                           imu_acc_y_g=sample['acc_g'][1],
                           imu_acc_z_g=sample['acc_g'][2],
                           imu_gyr_x_dps=sample['gyr_dps'][0],
                           imu_gyr_y_dps=sample['gyr_dps'][1],
                           imu_gyr_z_dps=sample['gyr_dps'][2],
                           imu_temp_c100=values['temp_c100'] if temp_valid else None,
                           imu_temp_c=sample['temp_c'], imu_source=sample['source'])

    def analyze(self, timestamp=None):
        now = time.monotonic()
        if now - self.last_analysis < 0.25:
            return
        self.last_analysis = now
        for channel, tracker, name in ((self.ecg, self.r_tracker, 'R'), (self.resp, self.b_tracker, 'BREATH')):
            for sample, interval in tracker.update(channel):
                values = {'sample_index': sample.index,
                          'sample_time_s': ((sample.mono_us - self.origin_us) / 1e6
                                            if sample.mono_us is not None else self._sample_time(sample.index)),
                          'device_ts_us': sample.mono_us, 'device_utc_us': sample.utc_us,
                          'ads_sps': channel.clock_rate,
                          'device_revision': self.device_revision, 'device_epoch': self.device_epoch,
                          'note': {'polarity': tracker.polarity, 'segment': sample.segment,
                                   'interval_valid': interval.valid if interval else None}}
                if name == 'R':
                    values.update(ch2_raw=sample.raw, ch2_hp_uV=sample.hp * sample.lsb_uv,
                                  ch2_filtered_uV=sample.processed * sample.lsb_uv,
                                  ch2_filter_revision=sample.filter_revision,
                                  rr_ms=interval.milliseconds if interval else None)
                else:
                    values.update(ch1_resp_input=sample.raw,
                                  ch1_hp_uV=sample.hp * sample.lsb_uv,
                                  ch1_filtered_uV=sample.processed * sample.lsb_uv,
                                  ch1_filter_revision=sample.filter_revision,
                                  resp_period_s=interval.milliseconds / 1000 if interval else None)
                self.log.write(name, timestamp, **values)
        metrics = self._metrics(now)
        self.log.write('ANALYSIS', timestamp, **metrics)

    def _metrics(self, now):
        data_fresh = self.connected and self.last_data_at is not None and now - self.last_data_at < DATA_STALE_S
        result = {}
        for channel, tracker in ((self.ecg, self.r_tracker), (self.resp, self.b_tracker)):
            latest = channel.samples[-1].index if channel.samples else 0
            ok = (self.connected and data_fresh and channel.input_valid and channel.samples
                  and channel.samples[-1].valid and tracker.segment == channel.segment)
            metrics = tracker.metrics(latest, bool(ok), channel.clock_rate)
            result.update({k: v for k, v in metrics.items() if k in CSV_COLUMNS})
        return result

    def snapshot(self, include_samples=True):
        with self.lock:
            now = time.monotonic()
            data_fresh = self.connected and self.last_data_at is not None and now - self.last_data_at < DATA_STALE_S
            status_fresh = (self.connected and self.last_status_at is not None
                            and now - self.last_status_at < STATUS_STALE_S)
            status = dict(self.last_status) if self.last_status is not None else None
            usage = {}
            for name, channel in (('ch1', self.resp), ('ch2', self.ecg)):
                latest = channel.samples[-1].index if channel.samples else 0
                raw = [s.raw for s in reversed(channel.samples) if s.index >= latest - channel.clock_rate * 5]
                if raw and data_fresh:
                    lo, hi = min(raw), max(raw)
                    if status_fresh and status:
                        lo, hi = min(lo, status[name + '_min']), max(hi, status[name + '_max'])
                    usage[name] = adc_usage(lo, hi)
                else:
                    usage[name] = None
            selftest_fresh = (self.connected and self.last_selftest_at is not None
                              and now - self.last_selftest_at < SELFTEST_STALE_S)
            if self.last_selftest is not None:
                reported_mv = self.last_selftest['battery_mv']
                battery = reported_mv if selftest_fresh and reported_mv != 0xFFFF else None
            else:  # Legacy firmware reports voltage only in type 0x02.
                battery = status['battery_mv'] if status_fresh and status and status['battery_mv'] != 0xFFFF else None
            imu_fresh = (self.connected and self.last_imu_at is not None
                         and now - self.last_imu_at < DATA_STALE_S)
            return {'device': self.device_configuration(), 'control_supported': self.control_supported,
                    'control_busy': self.control_busy, 'control_message': self.control_message,
                    'filters': self.filter_configuration(), 'connection': self.connection, 'connected': self.connected, 'error': self.error,
                    'data_fresh': data_fresh, 'status_fresh': status_fresh, 'status': status,
                    'selftest': dict(self.last_selftest) if self.last_selftest is not None else None,
                    'selftest_fresh': selftest_fresh,
                    'clock_sync': self.clock_sync, 'ecg_sps': self.ecg.fs, 'resp_sps': self.resp.fs,
                    'resp_full_rate': self.resp_full_rate,
                    'resp_processing_mode': self.respiration_configuration()['mode'],
                    'timed_stream_seen': self.timed_stream_seen,
                    'origin_us': self.origin_us, 'missing_edges': self.missing_edges,
                    'device_time_gaps': self.device_time_gaps,
                    'device_pause_us': self.device_pause_us,
                    'imu_fresh': imu_fresh, 'imu': dict(self.last_imu) if self.last_imu else None,
                    'imu_samples': self.imu_samples, 'imu_lost_packets': self.imu_lost_packets,
                    'last_flags': self.last_flags, 'battery_mv': battery, 'usage': usage,
                    'electrodes': electrode_states(status, status_fresh and self.device_state not in ctl.NOT_RUNNING,
                                                    self.last_flags, self.device_registers[7], self.device_registers[6]),
                    'metrics': self._metrics(now), 'r_total': self.r_tracker.total,
                    'breath_total': self.b_tracker.total, 'blocks': self.blocks, 'samples': self.samples,
                    'lost_blocks': self.lost_blocks, 'crc_errors': self.parser.crc_errors,
                    'malformed': self.parser.malformed, 'notifications': self.notifications,
                    'path': str(self.log.path) if self.log.path else None,
                    'origin': self.origin or 0,
                    'ecg': list(self.ecg.samples) if include_samples else [],
                    'resp': list(self.resp.samples) if include_samples else [],
                    'r_peaks': list(self.r_tracker.peaks) if include_samples else []}

    def close(self):
        with self.lock:
            if not self.closed:
                self.closed = True
                self.log.close({'ecg_samples': self.samples, 'resp_samples': self.blocks,
                                'lost_blocks': self.lost_blocks, 'crc_errors': self.parser.crc_errors,
                                'missing_drdy_sequences': self.missing_edges,
                                'device_time_gaps': self.device_time_gaps,
                                'device_pause_us': self.device_pause_us,
                                'r_peaks': self.r_tracker.total, 'breath_peaks': self.b_tracker.total,
                                'imu_samples': self.imu_samples, 'imu_lost_packets': self.imu_lost_packets,
                                'malformed': self.parser.malformed, 'notifications': self.notifications})

async def find_device():
    from bleak import BleakScanner

    def matches(device, advertisement):
        name = advertisement.local_name or device.name or ''
        services = {u.lower() for u in (advertisement.service_uuids or [])}
        return name == DEVICE_NAME or SVC_UUID in services

    device = await BleakScanner.find_device_by_filter(matches, timeout=15)
    if device is None:
        raise RuntimeError('15 秒内未找到 ECG-H2；请确认板子已启动，且未被其他程序连接。')
    return device


def readable_error(error):
    try:
        from bleak.exc import BleakBluetoothNotAvailableError
        if isinstance(error, BleakBluetoothNotAvailableError):
            reason = error.reason.name
            if reason == 'POWERED_OFF':
                return '电脑蓝牙未开启。请在 Windows 设置 → 蓝牙和设备中打开蓝牙，再点击“连接 / 重试”。'
            return f'电脑蓝牙不可用（{reason}）；请检查蓝牙适配器、驱动和系统权限。'
    except ImportError:
        pass
    if isinstance(error, ImportError):
        return f'缺少依赖：{error}。请安装 bleak numpy scipy pyqtgraph PyQt5。'
    return f'{type(error).__name__}: {error}'


class BleThread(threading.Thread):
    def __init__(self, sink):
        super().__init__(name='ECG-BLE', daemon=True)
        self.sink = sink
        self.stop_request = threading.Event()
        self.loop = self.task = self.client = self.command_lock = None
        self.pending_commands = {}
        self.request_id = 0
        self.command_timeout = 10.0

    def stop(self):
        # Disconnect the PC only; it is NOT an ADS STOP command.
        self.stop_request.set()
        loop, task = self.loop, self.task
        if loop is not None and task is not None:
            try:
                loop.call_soon_threadsafe(task.cancel)
            except RuntimeError:
                pass

    def request_command(self, opcode, registers=None):
        values = ctl.normalize_registers(registers or {})
        ctl.encode_command(opcode, 1, values)
        with self.sink.lock:
            if self.client is None or self.loop is None or self.loop.is_closed() or not self.sink.control_supported:
                self.sink.set_control_message('无法发送：尚未连接支持远程控制的新固件。')
                return None
            if 1 in values and not self.sink.device_configuration()['rate_control']:
                self.sink.set_control_message('无法发送：当前固件未确认支持远程采样率设置。')
                return None
            if self.sink.control_busy:
                self.sink.set_control_message('已有命令正在执行，请等待硬件确认。')
                return None
            self.sink.control_busy = True
            self.sink.control_message = f'{ctl.OP_NAMES[opcode]}：准备发送…'
        coroutine = self.send_command(opcode, values)
        try:
            future = asyncio.run_coroutine_threadsafe(coroutine, self.loop)
        except RuntimeError:
            coroutine.close()
            self.sink.set_control_message('无法发送：蓝牙任务已退出。', busy=False)
            return None
        # Consume exceptions: the UI reads the locked result message, not Qt
        # widgets from this worker callback. CLI can use the same API.
        def consume(done):
            if not done.cancelled():
                done.exception()
        future.add_done_callback(consume)
        return future

    async def send_command(self, opcode, registers=None):
        values = ctl.normalize_registers(registers or {})
        async with self.command_lock:
            self.request_id = self.request_id % 65535 + 1
            request_id = self.request_id
            wire = ctl.encode_command(opcode, request_id, values)
            future = asyncio.get_running_loop().create_future()
            self.pending_commands[request_id] = (opcode, future)
            self.sink.command_sent(opcode, request_id, values)
            try:
                async def write_and_wait():
                    await self.client.write_gatt_char(ctl.CONTROL_UUID, wire, response=True)
                    return await future
                reply = await asyncio.wait_for(write_and_wait(), timeout=self.command_timeout)
                if reply['result'] == ctl.HW_ERROR:
                    raise RuntimeError('ADS 复位 / 配置 / 回读 / 中断设置失败；详见自检。')
                suffix = '已暂存；下次配置 ADS 时应用。' if reply['result'] == ctl.STAGED else ctl.STATE_NAMES[reply['state']]
                self.sink.set_control_message(f'{ctl.OP_NAMES[opcode]}：设备确认 · {suffix}', busy=False)
                return reply
            except asyncio.TimeoutError:
                if opcode != ctl.QUERY:
                    with self.sink.lock:
                        self.sink.control_known = self.sink.stream_config_known = False
                        self.sink.device_state = None
                        self.sink.ecg.lsb_uv = self.sink.resp.lsb_uv = math.nan
                        self.sink._break()
                        self.sink.r_tracker.restart()
                        self.sink.b_tracker.restart()
                self.sink.set_control_message('命令确认超时；可能已执行，不自动重发。请读取设备配置确认。', busy=False)
                raise
            except asyncio.CancelledError:
                self.sink.set_control_message('命令等待已取消；请重连后读取设备状态。', busy=False)
                raise
            except Exception as error:
                self.sink.set_control_message(f'命令失败：{error}', busy=False)
                raise
            finally:
                self.pending_commands.pop(request_id, None)
                with self.sink.lock:
                    self.sink.control_busy = False

    def on_notification(self, _sender, data):
        for reply in self.sink.notification(data) or []:
            pending = self.pending_commands.get(reply['request_id'])
            if pending is not None and pending[0] == reply['opcode'] and not pending[1].done():
                pending[1].set_result(reply)

    async def sync_clock(self, client):
        # Lowest RTT of several uncached reads limits queueing/asymmetry.
        samples = []
        for _ in range(5):
            mono_start, utc_start = time.monotonic_ns(), time.time_ns()
            value = await client.read_gatt_char(CLOCK_UUID, use_cached=False)
            elapsed = time.monotonic_ns() - mono_start
            if len(value) != 8:
                raise ValueError('H2 授时读回长度错误')
            if abs(time.time_ns() - utc_start - elapsed) <= 20_000_000:
                samples.append((elapsed, int.from_bytes(value, 'little'), (utc_start + elapsed // 2) // 1000))
        if not samples:
            raise ValueError('电脑系统时钟在校时过程中跳变')
        elapsed, device_us, utc_us = min(samples)
        await client.write_gatt_char(CLOCK_UUID, struct.pack('<QQ', device_us, utc_us), response=True)
        self.sink.set_clock_sync({'device_ts_us': device_us, 'device_utc_us': utc_us,
                                  'rtt_us': elapsed // 1000})

    async def try_sync_clock(self, client):
        try:
            async with self.command_lock:
                await asyncio.wait_for(self.sync_clock(client), timeout=8)
        except Exception as error:
            with self.sink.lock:
                self.sink._record_control_event('CLOCK_SYNC_FAILED', {'error': str(error)})

    async def session(self):
        from bleak import BleakClient
        self.loop = asyncio.get_running_loop()
        self.task = asyncio.current_task()
        self.command_lock = asyncio.Lock()
        if self.stop_request.is_set():
            self.sink.set_connection('已停止')
            return
        self.sink.set_connection('扫描 ECG-H2…')
        device = await find_device()
        disconnected = asyncio.Event()
        loop = self.loop

        def on_disconnect(_):
            if not loop.is_closed():
                loop.call_soon_threadsafe(disconnected.set)

        self.sink.set_connection(f'正在连接 {device.address}…')
        async with BleakClient(device, disconnected_callback=on_disconnect) as client:
            self.client = client
            self.sink.set_connection(f'已连接 {DEVICE_NAME}', connected=True)
            supported = client.services.get_characteristic(ctl.CONTROL_UUID) is not None
            has_clock = client.services.get_characteristic(CLOCK_UUID) is not None
            self.sink.set_control_support(supported)
            try:
                if has_clock:
                    await self.try_sync_clock(client)
                await client.start_notify(CHAR_UUID, self.on_notification)
                if supported:
                    try:
                        await self.send_command(ctl.QUERY)
                    except Exception:
                        pass  # retain raw recording; do not pretend query succeeded
                # Reconnection never sends START: a paused board stays paused.
                if not has_clock:
                    await disconnected.wait()
                while not disconnected.is_set():
                    try:
                        await asyncio.wait_for(disconnected.wait(), CLOCK_SYNC_INTERVAL)
                    except asyncio.TimeoutError:
                        await self.try_sync_clock(client)
            finally:
                self.client = None
                for _opcode, future in self.pending_commands.values():
                    if not future.done(): future.cancel()
        self.sink.set_connection('蓝牙连接已断开；点击“连接 / 重试”开始新会话。')

    def run(self):
        try:
            asyncio.run(self.session())
        except asyncio.CancelledError:
            self.sink.set_connection('已停止')
        except Exception as error:
            message = readable_error(error)
            self.sink.set_connection(message, error=message)
        finally:
            self.client = None
            self.sink.close()


def cli_line(snapshot):
    m = snapshot['metrics']
    battery = number(snapshot['battery_mv'] / 1000 if snapshot['battery_mv'] is not None else None, 3, ' V')
    usage = ' / '.join(number(snapshot['usage'][ch][0] if snapshot['usage'][ch] else None, 1, '%') for ch in ('ch1', 'ch2'))
    leads = ', '.join(name + ':' + snapshot['electrodes'][name][0] for name in ('IN2P', 'IN2N'))
    state = ctl.STATE_NAMES.get(snapshot['device']['state'], '旧固件 / 状态未知')
    imu = snapshot.get('imu')
    if imu and snapshot.get('imu_fresh'):
        imu_text = (f'acc=[{imu["acc_g"][0]:+.2f},{imu["acc_g"][1]:+.2f},{imu["acc_g"][2]:+.2f}]g '
                    f'gyr=[{imu["gyr_dps"][0]:+.1f},{imu["gyr_dps"][1]:+.1f},{imu["gyr_dps"][2]:+.1f}]dps '
                    f'temp={number(imu["temp_c"], 2, " C") if imu["temp_valid"] else "--"}')
    else:
        imu_text = 'BMI270 --'
    return (f"ADS {state}  HR {number(m.get('hr_bpm'), 0, ' bpm')}  "
            f"RR {number(m.get('rr_ms'), 0, ' ms')}  "
            f"呼吸 {number(m.get('resp_bpm'), 1, ' /min')}  电池 {battery}  "
            f"SDNN {number(m.get('sdnn_ms'), 1)} / RMSSD {number(m.get('rmssd_ms'), 1)} ms  "
            f"pNN50 {number(m.get('pnn50_pct'), 1, '%')}  "
            f"ADC CH1/2 {usage}  {imu_text}  ECG 丢块 {snapshot['lost_blocks']}  "
            f"DRDY 序号缺 {snapshot['missing_edges']}  "
            f"采集暂停 {snapshot['device_time_gaps']} 次 / {snapshot['device_pause_us'] / 1e6:.1f} s  "
            f"IMU 丢包 {snapshot['imu_lost_packets']}  CRC {snapshot['crc_errors']}  {leads}"
            f" | 自检：{'；'.join(selftest_lines(snapshot))}")


def plot_points(samples, origin, scale, sweep=False, filter_revision=None, clock_rate=ECG_SPS, origin_us=None):
    """Insert NaNs at discontinuities; never interpolate missing samples."""
    x, y = [], []
    previous = None
    for sample in samples:
        seconds = ((sample.mono_us - origin_us) / 1e6 if sample.mono_us is not None and origin_us is not None
                   else (sample.index - origin) / clock_rate)
        xx = seconds % 5 if sweep else seconds
        value = sample.processed if scale[1] else sample.raw
        if scale[1] and filter_revision is not None and sample.filter_revision != filter_revision:
            value = math.nan
        if previous is not None:
            last, last_x = previous
            if sample.segment != last.segment or xx < last_x:
                x.append(xx)
                y.append(math.nan)
        x.append(xx)
        y.append(value * (sample.lsb_uv if sample.lsb_uv is not None else scale[0]))
        previous = sample, xx
    return x, y


def create_window(start=True, worker_factory=BleThread):
    import pyqtgraph as pg
    from PyQt5 import QtCore, QtWidgets
    pg.setConfigOptions(antialias=False, useOpenGL=False)

    class Window(QtWidgets.QWidget):
        def __init__(self):
            super().__init__()
            self.sink = Sink()
            self.worker = None
            self.filter_dialog = None
            self.resp_mode_control = None
            self.register_dialog = None
            self.register_controls = {}
            self.register_refresh_pending = False
            self.filter_controls = {}
            self.filter_dialog_rate = None
            self.loading_filters = False
            self.setWindowTitle('ECG-H2 · 心电 / 呼吸 / 电池监测')
            self.resize(1400, 850)
            self.setStyleSheet('''
                QWidget { background:#101827; color:#dbe5f1; font-family:"Microsoft YaHei UI"; font-size:13px; }
                QPushButton { background:#233650; padding:8px 16px; border:1px solid #36516c; border-radius:5px; }
                QPushButton:hover { background:#315171; } QPushButton:disabled { color:#65758b; }
                QGroupBox { border:1px solid #2c3e54; border-radius:8px; margin-top:12px; padding:12px; }
                QGroupBox::title { subcontrol-origin:margin; left:12px; padding:0 5px; color:#92aecf; }
                QScrollArea { border:0; } QCheckBox { padding:6px; }
            ''')
            root = QtWidgets.QVBoxLayout(self)
            header = QtWidgets.QHBoxLayout()
            title = QtWidgets.QLabel('ECG-H2  /  心电与呼吸')
            title.setStyleSheet('font-size:21px; font-weight:600;')
            header.addWidget(title)
            header.addStretch()
            self.processed_check = QtWidgets.QCheckBox('显示处理后波形')
            self.processed_check.setChecked(True)
            self.processed_check.setToolTip('图形和检测使用当前启用的滤波链；取消勾选仅查看原始波形，不改变检测。')
            header.addWidget(self.processed_check)
            self.filter_button = QtWidgets.QPushButton('滤波设置…')
            self.filter_button.clicked.connect(self.open_filter_settings)
            header.addWidget(self.filter_button)
            self.connect_button = QtWidgets.QPushButton('连接 / 重试')
            self.stop_button = QtWidgets.QPushButton('断开连接')
            header.addWidget(self.connect_button)
            header.addWidget(self.stop_button)
            root.addLayout(header)
            remote = QtWidgets.QHBoxLayout()
            remote.addWidget(QtWidgets.QLabel('ADS 远程控制'))
            self.register_button = QtWidgets.QPushButton('寄存器设置…')
            self.device_start_button = QtWidgets.QPushButton('开始传输')
            self.device_stop_button = QtWidgets.QPushButton('停止传输')
            self.register_button.clicked.connect(self.open_register_settings)
            self.device_start_button.clicked.connect(lambda: self.send_device_command(ctl.START))
            self.device_stop_button.clicked.connect(lambda: self.send_device_command(ctl.STOP))
            for button in (self.register_button, self.device_start_button, self.device_stop_button):
                remote.addWidget(button)
            self.control_label = QtWidgets.QLabel()
            self.control_label.setWordWrap(True)
            remote.addWidget(self.control_label, 1)
            root.addLayout(remote)
            content = QtWidgets.QHBoxLayout()
            root.addLayout(content, 1)
            plots = pg.GraphicsLayoutWidget()
            plots.setBackground('#101827')
            content.addWidget(plots, 3)
            self.resp_plot = plots.addPlot(title='CH1 呼吸 · 10 秒滚动')
            self.resp_plot.setLabel('left', 'CH1', units='µV')
            self.resp_plot.setLabel('bottom', '采集时间', units='s')
            self.resp_curve = self.resp_plot.plot(pen=pg.mkPen('#f5a342', width=2))
            plots.nextRow()
            self.ecg_plot = plots.addPlot(title='CH2 ECG · 5 秒扫描')
            self.ecg_plot.setLabel('left', 'CH2', units='µV')
            self.ecg_plot.setLabel('bottom', '扫描时间', units='s')
            self.ecg_curve = self.ecg_plot.plot(pen=pg.mkPen('#38bdf8', width=1.5))
            self.r_dots = self.ecg_plot.plot(pen=None, symbol='o', symbolSize=7,
                                           symbolBrush='#fb7185', symbolPen=None)
            self.scan_line = pg.InfiniteLine(angle=90, pen=pg.mkPen('#91a4bb', style=QtCore.Qt.DotLine))
            self.ecg_plot.addItem(self.scan_line)
            self.ecg_plot.setXRange(0, 5, padding=0)
            for plot in (self.resp_plot, self.ecg_plot):
                plot.showGrid(x=True, y=True, alpha=0.18)
                plot.setMouseEnabled(x=False, y=True)
                plot.hideButtons()
                plot.getAxis('left').enableAutoSIPrefix(False)
            sidebar = QtWidgets.QWidget()
            sidebar.setMinimumWidth(350)
            side_layout = QtWidgets.QVBoxLayout(sidebar)
            side_layout.setContentsMargins(3, 0, 3, 0)
            self.selftest_label = self.card(side_layout, '设备自检')
            self.metric_label = self.card(side_layout, '实时指标')
            self.hrv_label = self.card(side_layout, 'HRV · 最近 60 秒 · 时域')
            self.imu_label = self.card(side_layout, 'BMI270 / IMU / Temperature')
            self.status_label = self.card(side_layout, '设备 / 导联 / ADC 状态')
            side_layout.addStretch()
            scroll = QtWidgets.QScrollArea()
            scroll.setWidgetResizable(True)
            scroll.setMinimumWidth(390)
            scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
            scroll.setWidget(sidebar)
            content.addWidget(scroll, 1)
            self.connection_label = QtWidgets.QLabel()
            self.connection_label.setWordWrap(True)
            root.addWidget(self.connection_label)
            self.file_label = QtWidgets.QLabel('收到第一帧有效数据后开始保存到 date/；每次会话一个 CSV。')
            self.file_label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
            self.file_label.setWordWrap(True)
            root.addWidget(self.file_label)
            caption = QtWidgets.QLabel('滤波器独立开关，默认仅高通；原始数据不改写。配置变更后重新预热，检测不跨配置拼接。红点 / 短窗指标仅供实验，不用于诊断。')
            caption.setStyleSheet('color:#8095af; font-size:11px;')
            caption.setWordWrap(True)
            root.addWidget(caption)
            self.connect_button.clicked.connect(self.connect_device)
            self.stop_button.clicked.connect(self.stop_device)
            self.timer = QtCore.QTimer(self)
            self.timer.timeout.connect(self.update_display)
            self.timer.start(100)
            self.update_display()
            if start:
                QtCore.QTimer.singleShot(0, self.connect_device)

        def card(self, layout, title):
            box = QtWidgets.QGroupBox(title)
            group = QtWidgets.QVBoxLayout(box)
            label = QtWidgets.QLabel()
            label.setTextFormat(QtCore.Qt.RichText)
            label.setWordWrap(True)
            label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
            group.addWidget(label)
            layout.addWidget(box)
            return label

        def connect_device(self):
            if self.worker is not None and self.worker.is_alive():
                return
            # A retry/reconnect is a new acquisition session, never a new file
            # inside an already running session.
            selected = self.sink.get_filter_settings()
            self.sink.close()
            self.sink = Sink(filter_settings=selected)
            self.worker = worker_factory(self.sink)
            self.worker.start()
            self.update_display()

        def send_device_command(self, opcode, registers=None):
            try:
                if self.worker is None:
                    self.sink.set_control_message('无法发送：请先连接设备。')
                    return None
                future = self.worker.request_command(opcode, registers)
                if future is not None and opcode in (ctl.QUERY, ctl.SET_REGISTERS):
                    self.register_refresh_pending = True
                self.update_display()
                return future
            except (ValueError, RuntimeError) as error:
                self.sink.set_control_message(f'命令未发送：{error}')
                self.update_display()
                return None

        def load_register_controls(self):
            registers = self.sink.snapshot(False)['device']['registers']
            for register in ctl.REGISTERS:
                widget = self.register_controls[register.address]
                value = registers.get(register.name, register.default)
                if register.address == 1:
                    widget.setCurrentIndex(value)
                else:
                    widget.setValue(value)

        def reset_register_controls(self):
            for register in ctl.REGISTERS:
                widget = self.register_controls[register.address]
                if register.address == 1:
                    widget.setCurrentIndex(register.default)
                else:
                    widget.setValue(register.default)

        def apply_register_controls(self):
            device = self.sink.device_configuration()
            values = {}
            for address, spin in self.register_controls.items():
                if address == 1:
                    if device['rate_control']:
                        values[1] = spin.currentData()
                else:
                    spin.interpretText()
                    values[address] = spin.value()
            values = {address: value for address, value in values.items()
                      if value != device['registers'].get(ctl.BY_ADDRESS[address].name)}
            if values:
                self.send_device_command(ctl.SET_REGISTERS, values)
            else:
                self.sink.set_control_message('没有要应用的寄存器变化。')
                self.update_display()

        def open_register_settings(self):
            if self.register_dialog is None:
                self.register_dialog = QtWidgets.QDialog(self)
                self.register_dialog.setWindowTitle('ADS1292R · 白名单寄存器配置')
                self.register_dialog.setMinimumWidth(740)
                layout = QtWidgets.QVBoxLayout(self.register_dialog)
                explanation = QtWidgets.QLabel(
                    '采样率可选 125 / 250 / 500 / 1000 SPS，其他字段按白名单校验。\n'
                    '采集中应用：暂停 → 硬件复位 → 配置 / 回读校验 → 恢复。\n'
                    '停止时应用：仅暂存，ADS 保持未配置，直到“开始传输”。设置仅保存在 RAM，上电恢复固件默认值。')
                explanation.setWordWrap(True)
                layout.addWidget(explanation)
                grid = QtWidgets.QGridLayout()
                for column, text in enumerate(('寄存器', '地址', '设置值', '二进制', '字段提示')):
                    grid.addWidget(QtWidgets.QLabel(text), 0, column)
                for row, register in enumerate(ctl.REGISTERS, 1):
                    if register.address == 1:
                        spin = QtWidgets.QComboBox()
                        for code, rate in enumerate(ctl.SAMPLE_RATES):
                            spin.addItem(f'{rate} SPS', code)
                        spin.setCurrentIndex(register.default)
                    else:
                        spin = QtWidgets.QSpinBox()
                        spin.setRange(0, 255)
                        spin.setDisplayIntegerBase(16)
                        spin.setPrefix('0x')
                        spin.setKeyboardTracking(False)
                    spin.setMinimumWidth(85)
                    spin.setToolTip(register.hint)
                    binary = QtWidgets.QLabel()
                    binary.setMinimumWidth(80)
                    signal = spin.currentIndexChanged if register.address == 1 else spin.valueChanged
                    signal.connect(lambda value, label=binary: label.setText(f'{value:08b}'))
                    hint = QtWidgets.QLabel(register.hint)
                    hint.setWordWrap(True)
                    self.register_controls[register.address] = spin
                    for col, widget in enumerate((QtWidgets.QLabel(register.name),
                                                  QtWidgets.QLabel(f'0x{register.address:02X}'), spin, binary, hint)):
                        grid.addWidget(widget, row, col)
                    if register.address != 1:
                        spin.setValue(register.default)
                    binary.setText(f'{register.default:08b}')
                layout.addLayout(grid)
                self.register_result_label = QtWidgets.QLabel()
                self.register_result_label.setWordWrap(True)
                layout.addWidget(self.register_result_label)
                buttons = QtWidgets.QHBoxLayout()
                self.register_query_button = QtWidgets.QPushButton('读取设备配置')
                self.register_query_button.setToolTip('查询固件缓存：运行时为上次通过回读校验的配置；停止时为待应用配置，不触发硬件复位。')
                self.register_query_button.clicked.connect(lambda: self.send_device_command(ctl.QUERY))
                defaults = QtWidgets.QPushButton('填入默认值')
                defaults.setToolTip('只修改编辑框；需要点击“应用到设备”才发送。')
                defaults.clicked.connect(self.reset_register_controls)
                self.register_apply_button = QtWidgets.QPushButton('应用到设备')
                self.register_apply_button.clicked.connect(self.apply_register_controls)
                close = QtWidgets.QPushButton('关闭')
                close.clicked.connect(self.register_dialog.hide)
                for button in (self.register_query_button, defaults, self.register_apply_button, close):
                    buttons.addWidget(button)
                layout.addLayout(buttons)
            self.load_register_controls()
            self.update_display()
            self.register_dialog.show()
            self.register_dialog.raise_()
            self.register_dialog.activateWindow()

        def open_filter_settings(self):
            if self.filter_dialog is None:
                self.filter_dialog = QtWidgets.QDialog(self)
                self.filter_dialog.setWindowTitle('滤波设置 · 每路独立启用')
                self.filter_dialog.setMinimumWidth(580)
                layout = QtWidgets.QVBoxLayout(self.filter_dialog)
                explanation = QtWidgets.QLabel(
                    '呼吸默认使用 201 阶线性相位 FIR 抗混叠，再按 10:1 抽取；原始 CH1 ADC 点始终逐点保存。\n'
                    '之后依次应用高通 → ECG 陷波 → 低通。改变设置会重置该通道并重新预热。')
                explanation.setWordWrap(True)
                layout.addWidget(explanation)
                self.resp_mode_control = QtWidgets.QCheckBox('全速呼吸处理（调试）')
                self.resp_mode_control.setToolTip(
                    '直接以 ADS 原始采样率处理 CH1，不执行 FIR 和抽取；会增加约 10 倍呼吸处理运算。')
                self.resp_mode_control.toggled.connect(self.apply_resp_mode)
                layout.addWidget(self.resp_mode_control)
                for name, title, fs in (('ecg', 'CH2 ECG', self.sink.ecg.fs),
                                       ('resp', 'CH1 呼吸', self.sink.resp.fs)):
                    box = QtWidgets.QGroupBox(title)
                    grid = QtWidgets.QGridLayout(box)
                    grid.addWidget(QtWidgets.QLabel('启用 / 类型'), 0, 0)
                    grid.addWidget(QtWidgets.QLabel('频率 (Hz)'), 0, 1)
                    if name == 'ecg':
                        grid.addWidget(QtWidgets.QLabel('Q'), 0, 2)
                    controls = {}
                    stages = [('hp', '高通 · 二阶')]
                    if name == 'ecg':
                        stages.append(('notch', '工频陷波 · 二阶'))
                    stages.append(('lp', '低通 · 二阶'))
                    for row, (key, label) in enumerate(stages, 1):
                        check = QtWidgets.QCheckBox(label)
                        frequency = QtWidgets.QDoubleSpinBox()
                        frequency.setDecimals(3)
                        frequency.setRange(0.001, fs / 2 - 0.001)
                        frequency.setSingleStep(0.01 if key == 'hp' else 1.0 if name == 'ecg' else 0.1)
                        frequency.setKeyboardTracking(False)
                        frequency.setToolTip(f'必须在 0 与 {fs / 2:g} Hz 之间；高通 / 低通为截止频率。')
                        controls[key + '_enabled'] = check
                        controls[key + '_hz'] = frequency
                        grid.addWidget(check, row, 0)
                        grid.addWidget(frequency, row, 1)
                        if key == 'notch':
                            quality = QtWidgets.QDoubleSpinBox()
                            quality.setRange(1.0, 200.0)
                            quality.setDecimals(1)
                            quality.setSingleStep(1.0)
                            quality.setKeyboardTracking(False)
                            quality.setToolTip('Q 越高，陷波越窄；带宽约为中心频率 / Q。')
                            controls['notch_q'] = quality
                            grid.addWidget(quality, row, 2)
                    self.filter_controls[name] = controls
                    layout.addWidget(box)
                self.filter_error = QtWidgets.QLabel()
                self.filter_error.setWordWrap(True)
                self.filter_error.setStyleSheet('color:#fbbf24;')
                layout.addWidget(self.filter_error)
                hint = QtWidgets.QLabel('默认仅高通；低通和陷波默认关闭。呼吸不提供工频陷波。')
                hint.setWordWrap(True)
                layout.addWidget(hint)
                buttons = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Close)
                buttons.button(QtWidgets.QDialogButtonBox.Close).setText('关闭')
                reset = buttons.addButton('恢复默认', QtWidgets.QDialogButtonBox.ResetRole)
                reset.clicked.connect(self.reset_filter_settings)
                buttons.rejected.connect(self.filter_dialog.hide)
                layout.addWidget(buttons)
                for controls in self.filter_controls.values():
                    for widget in controls.values():
                        signal = widget.toggled if isinstance(widget, QtWidgets.QCheckBox) else widget.valueChanged
                        signal.connect(lambda _value: self.apply_filter_controls())
            self.load_filter_controls(self.sink.get_filter_settings())
            self.filter_dialog.show()
            self.filter_dialog.raise_()
            self.filter_dialog.activateWindow()

        def load_filter_controls(self, settings):
            self.loading_filters = True
            try:
                self.resp_mode_control.setChecked(self.sink.resp_full_rate)
                self.resp_mode_control.setEnabled(self.sink.timed_stream_seen)
                for name, controls in self.filter_controls.items():
                    values = settings[name].to_dict()
                    fs = getattr(self.sink, name).fs
                    for key, widget in controls.items():
                        if key.endswith('_hz'):
                            widget.setMaximum(fs / 2 - 0.001)
                            widget.setToolTip(f'必须小于奈奎斯特频率 {fs / 2:g} Hz。')
                        if isinstance(widget, QtWidgets.QCheckBox):
                            widget.setChecked(values[key])
                        else:
                            widget.setValue(values[key])
                self.filter_error.clear()
                self.set_filter_control_enabled()
                self.filter_dialog_rate = self.sink.ecg.fs
            finally:
                self.loading_filters = False

        def apply_resp_mode(self, full_rate):
            if self.loading_filters:
                return
            try:
                self.sink.configure_resp_mode(full_rate)
            except ValueError as error:
                blocker = QtCore.QSignalBlocker(self.resp_mode_control)
                self.resp_mode_control.setChecked(self.sink.resp_full_rate)
                del blocker
                self.filter_error.setText(f'未应用：{error}')
                return
            self.load_filter_controls(self.sink.get_filter_settings())
            self.filter_error.setText('呼吸链已重置并重新预热；原始 ADC 记录不变。')
            self.update_display()

        def set_filter_control_enabled(self):
            for controls in self.filter_controls.values():
                for stage in ('hp', 'lp', 'notch'):
                    check = controls.get(stage + '_enabled')
                    if check is not None:
                        controls[stage + '_hz'].setEnabled(check.isChecked())
                        if stage == 'notch':
                            controls['notch_q'].setEnabled(check.isChecked())

        def apply_filter_controls(self):
            if self.loading_filters:
                return
            self.set_filter_control_enabled()
            selected = {}
            for name, controls in self.filter_controls.items():
                values = FilterSettings.defaults(name).to_dict()
                values.update({key: widget.isChecked() if isinstance(widget, QtWidgets.QCheckBox) else widget.value()
                               for key, widget in controls.items()})
                selected[name] = FilterSettings(**values)
            try:
                changes = self.sink.configure_filters(**selected)
            except ValueError as error:
                self.filter_error.setText(f'未应用：{error}。当前运行配置不变；修正参数后会自动应用。')
                return
            self.filter_error.setText('已应用；更改的通道正在重新预热。' if changes else '')
            self.update_display()

        def reset_filter_settings(self):
            self.load_filter_controls({name: FilterSettings.defaults(name) for name in ('ecg', 'resp')})
            self.apply_filter_controls()

        def stop_device(self):
            if self.worker is not None and self.worker.is_alive():
                self.worker.stop()
                self.connection_label.setText('正在断开 BLE 并关闭会话文件；不会发送 ADS 停止命令…')
                self.stop_button.setEnabled(False)

        def closeEvent(self, event):
            self.timer.stop()
            if self.worker is not None and self.worker.is_alive():
                self.worker.stop()
                self.worker.join(timeout=5)
                if self.worker.is_alive():
                    # Do not close a file from under a still-running BLE worker.
                    self.connection_label.setText('等待蓝牙任务退出… 请稍后再次关闭窗口。')
                    self.timer.start(100)
                    event.ignore()
                    return
            self.sink.close()
            if self.filter_dialog is not None:
                self.filter_dialog.close()
            if self.register_dialog is not None:
                self.register_dialog.close()
            event.accept()

        def update_display(self):
            snap = self.sink.snapshot()
            m = snap['metrics']
            can_remote = snap['connected'] and snap['control_supported'] and not snap['control_busy']
            for button in (self.register_button, self.device_start_button, self.device_stop_button):
                button.setEnabled(can_remote)
            self.control_label.setText(snap['control_message'])
            self.control_label.setStyleSheet('color:#fbbf24;' if any(w in snap['control_message'] for w in ('失败', '超时', '未发送', '配置不一致', '暂停')) else 'color:#92aecf;')
            if self.register_dialog is not None:
                self.register_controls[1].setEnabled(can_remote and snap['device']['rate_control'])
                self.register_query_button.setEnabled(can_remote)
                self.register_apply_button.setEnabled(can_remote and snap['device']['known'])
                self.register_result_label.setText(snap['control_message'])
                if self.register_refresh_pending and not snap['control_busy']:
                    self.register_refresh_pending = False
                    if snap['device']['known']:
                        self.load_register_controls()
            processed = self.processed_check.isChecked()
            rate, origin_us = snap['ecg_sps'], snap['origin_us']
            if self.resp_mode_control is not None:
                self.resp_mode_control.setEnabled(snap['timed_stream_seen'])
            if self.filter_dialog is not None and self.filter_dialog_rate != rate:
                self.load_filter_controls(self.sink.get_filter_settings())
            def time_s(sample):
                if sample.mono_us is not None and origin_us is not None:
                    return (sample.mono_us - origin_us) / 1e6
                return (sample.index - snap['origin']) / rate
            ecg, resp = snap['ecg'], snap['resp']
            if resp:
                end = time_s(resp[-1])
                tail = [s for s in resp if time_s(s) >= end - 10]
                x, y = plot_points(tail, snap['origin'], (LSB_CH1_UV, processed),
                                   filter_revision=snap['filters']['resp']['revision'], clock_rate=rate, origin_us=origin_us)
                self.resp_curve.setData(x, y, connect='finite')
                self.resp_plot.setXRange(max(0, end - 10), max(10, end), padding=0)
                self.fit_y(self.resp_plot, y)
            else:
                self.resp_curve.setData([], [])
                self.resp_plot.setXRange(0, 10, padding=0)
            if ecg:
                end = time_s(ecg[-1])
                tail = [s for s in ecg if time_s(s) >= end - 5]
                x, y = plot_points(tail, snap['origin'], (LSB_CH2_UV, processed), sweep=True,
                                   filter_revision=snap['filters']['ecg']['revision'], clock_rate=rate, origin_us=origin_us)
                self.ecg_curve.setData(x, y, connect='finite')
                self.fit_y(self.ecg_plot, y)
                peaks = [s for s in snap['r_peaks'] if time_s(s) >= end - 5]
                self.r_dots.setData([time_s(s) % 5 for s in peaks],
                                    [(s.processed if processed else s.raw) * (s.lsb_uv if s.lsb_uv is not None else LSB_CH2_UV) for s in peaks])
                self.scan_line.setPos(end % 5)
            else:
                self.ecg_curve.setData([], [])
                self.r_dots.setData([], [])
            ecg_source = FilterSettings(**snap['filters']['ecg']['settings']).description() if processed else '原始值'
            resp_source = FilterSettings(**snap['filters']['resp']['settings']).description() if processed else '原始值'
            resp_mode = ('全速调试' if snap['resp_full_rate'] else
                         'FIR ×10' if snap['timed_stream_seen'] else '旧协议 CH1')
            self.resp_plot.setTitle(f'CH1 呼吸 · 10 秒滚动 · {snap["resp_sps"]:g} SPS · {resp_mode} · {resp_source}')
            self.ecg_plot.setTitle(f'CH2 ECG · 5 秒扫描 · {rate:g} SPS · {ecg_source}')
            battery = number(snap['battery_mv'] / 1000 if snap['battery_mv'] is not None else None, 3)
            self.selftest_label.setText('<br>'.join(selftest_lines(snap)))
            self.metric_label.setText(
                '<table width="100%"><tr><td>心率</td><td>呼吸频率</td><td>电池电压</td></tr>'
                f'<tr><td><span style="font-size:28px;color:#38bdf8">{number(m.get("hr_bpm"))}</span></td>'
                f'<td><span style="font-size:28px;color:#f5a342">{number(m.get("resp_bpm"), 1)}</span></td>'
                f'<td><span style="font-size:24px;color:#34d399">{battery}</span></td></tr>'
                '<tr><td>bpm</td><td>次 / 分</td><td>V · 每 5 s</td></tr></table><br>'
                f'平均心率　{number(m.get("avg_hr_bpm"), 0, " bpm")}<br>'
                f'最近 RR　 {number(m.get("rr_ms"), 0, " ms")}<br>'
                f'呼吸周期　{number(m.get("resp_period_s"), 2, " s")}<br>'
                f'<span style="color:#8292a7">累计 R 候选 {snap["r_total"]} / 呼吸峰 {snap["breath_total"]}</span>')
            self.hrv_label.setText(
                f'SDNN　　 {number(m.get("sdnn_ms"), 1, " ms")}<br>'
                f'RMSSD　　{number(m.get("rmssd_ms"), 1, " ms")}<br>'
                f'pNN50　　 {number(m.get("pnn50_pct"), 1, " %")}<br>'
                f'有效 NN {m.get("nn_valid", 0)} / 排除 RR {m.get("nn_rejected", 0)}<br>'
                '<span style="color:#8292a7;font-size:11px">仅相邻且连续的有效 NN 参与差分；短窗结果仅作实验参考。</span>')
            imu = snap['imu']
            if imu and snap['imu_fresh']:
                ax, ay, az = imu['acc_g']
                gx, gy, gz = imu['gyr_dps']
                temp_text = number(imu['temp_c'], 2, ' C') if imu['temp_valid'] else '--'
                self.imu_label.setText(
                    f'accel [{ax:+.3f}, {ay:+.3f}, {az:+.3f}] g<br>'
                    f'gyro [{gx:+.2f}, {gy:+.2f}, {gz:+.2f}] dps<br>'
                    f'temperature {temp_text}<br>'
                    f'{imu["source"]} / status 0x{imu["status"]:02X} / '
                    f'sample {imu["sequence"]} / total {snap["imu_samples"]}')
            else:
                self.imu_label.setText('BMI270 data waiting / stale')
            status = snap['status'] or {}
            connection_color = '#34d399' if snap['connected'] else '#8292a7'
            stream_color = '#34d399' if snap['data_fresh'] else '#fbbf24'
            lines = [f'BLE <span style="color:{connection_color}">{"已连接" if snap["connected"] else "未连接"}</span>'
                     f'　数据 <span style="color:{stream_color}">{"实时" if snap["data_fresh"] else "等待 / 中断"}</span>']
            imu_color = '#34d399' if snap['imu_fresh'] else '#fbbf24'
            lines.append(f'BMI270 <span style="color:{imu_color}">{"live" if snap["imu_fresh"] else "waiting / stale"}</span>')
            state = ctl.STATE_NAMES.get(snap['device']['state'], '尚未读取' if snap['control_supported'] else '固定默认配置 / 无远程控制')
            lines.append(f'<b>ADS {state}</b>')
            if snap['device']['known'] or not snap['control_supported']:
                lines.append(f'CH1 增益 ×{snap["device"]["ch1_gain"]} / CH2 增益 ×{snap["device"]["ch2_gain"]}')
            if snap['device']['known']:
                regs = snap['device']['registers']
                if regs['CH2SET'] & 0x8F:
                    lines.append('<span style="color:#fbbf24">CH2 已关闭 / 非电极输入，暂停 R 波检测。</span>')
                if regs['CH1SET'] & 0x8F or regs['RESP1'] & 0xC0 != 0xC0:
                    lines.append('<span style="color:#fbbf24">CH1 输入 / 呼吸解调未启用，暂停呼吸检测。</span>')
            lines.append('状态包：' + ('有效' if snap['status_fresh'] else '尚无 / 超过 8 秒未更新'))
            for name in ('IN2P', 'IN2N', 'IN1P', 'IN1N', 'RLD'):
                text, color = snap['electrodes'][name]
                lines.append(f'{name}　<span style="color:{color}">{text}</span>')
            lines.append('<b>ADC 原始幅度 / 距离饱和</b>')
            for name, label in (('ch1', 'CH1 呼吸'), ('ch2', 'CH2 ECG')):
                usage = snap['usage'][name]
                value = f'使用 {usage[0]:.2f}% / 余量 {usage[1]:.2f}%' if usage else '--'
                color = '#fb7185' if usage and usage[0] >= 98 else '#dbe5f1'
                lines.append(f'{label}　<span style="color:{color}">{value}</span>')
            lines.extend([
                '<span style="color:#8292a7;font-size:11px">近 5 秒峰值 + 最新固件原始 ADC 统计（含 DC）。</span>',
                f'固件窗口 CH2 近饱和　{status.get("saturation_count", "--")} 次',
                f'DRDY 丢样 {status.get("dropped_total", "--")} / 坏帧 {status.get("bad_frames", "--")}',
                f'传输丢块 {snap["lost_blocks"]} / CRC 错误 {snap["crc_errors"]} / 格式错误 {snap["malformed"]}',
                f'DRDY 序号缺口（采集或传输） {snap["missing_edges"]}',
                f'设备时间间断 {snap["device_time_gaps"]} 次 / {snap["device_pause_us"] / 1e6:.3f} 秒',
                f'采集 {snap["samples"]} ECG 点 / {snap["blocks"]} 呼吸点',
            ])
            lines.append(f'IMU 已收 {snap["imu_samples"]} 包 / 序号缺 {snap["imu_lost_packets"]} 包')
            if snap['last_flags'] & 0x0F:
                lines.append('<span style="color:#fbbf24">该包有导联脱落 / 补样，已排除相关检测。</span>')
            if status.get('reason') == 2:
                lines.append('<span style="color:#fb7185">DRDY 中断：检查 ADS 采样与接线。</span>')
            self.status_label.setText('<br>'.join(lines))
            alive = self.worker is not None and self.worker.is_alive()
            self.connect_button.setEnabled(not alive)
            self.stop_button.setEnabled(alive and not self.worker.stop_request.is_set())
            self.connection_label.setText(snap['connection'])
            self.connection_label.setStyleSheet('color:#fb7185;' if snap['error'] else 'color:#92aecf;')
            if snap['path']:
                state = '会话文件（已关闭）' if self.sink.closed else '正在保存'
                self.file_label.setText(f'{state}：{snap["path"]}')
            else:
                self.file_label.setText(f'等待有效数据后保存到：{SAVE_DIR}（一个会话一个 CSV）')

        @staticmethod
        def fit_y(plot, values):
            finite = [v for v in values if math.isfinite(v)]
            if finite:
                lo, hi = min(finite), max(finite)
                padding = max(1.0, (hi - lo) * 0.12)
                plot.setYRange(lo - padding, hi + padding, padding=0)

    return Window()


def cli_command_reader(worker):
    while not worker.stop_request.is_set():
        line = sys.stdin.readline()
        if not line:
            return
        try:
            command = ctl.parse_cli_command(line)
            if command is not None:
                worker.request_command(*command)
        except (ValueError, RuntimeError) as error:
            print(f'命令未发送：{error}', flush=True)


def run_cli():
    sink = Sink()
    worker = BleThread(sink)
    worker.start()
    print('扫描 ECG-H2…  Ctrl+C 停止。默认仅高通；原始和处理后数据保存至 date/。', flush=True)
    if sys.stdin.isatty():
        print('设备命令：query / start / stop / rate 500 / set RESP1=0xF2 ...；Ctrl+C 仅断开电脑连接。', flush=True)
        threading.Thread(target=cli_command_reader, args=(worker,), name='ECG-CLI-commands', daemon=True).start()
    previous = None
    previous_control = None
    previous_selftest = None
    last_summary = 0.0
    try:
        while worker.is_alive():
            snap = sink.snapshot(include_samples=False)
            if snap['connection'] != previous:
                previous = snap['connection']
                print(previous, flush=True)
            if snap['control_message'] != previous_control:
                previous_control = snap['control_message']
                print(previous_control, flush=True)
            health = selftest_lines(snap)
            if snap['connected'] and (health != previous_selftest or
                    (snap['samples'] or snap['imu_fresh']) and time.monotonic() - last_summary >= 1):
                print(cli_line(snap), flush=True)
                last_summary = time.monotonic()
            previous_selftest = health
            time.sleep(0.1)
    except KeyboardInterrupt:
        print('\n正在停止并保存…', flush=True)
        worker.stop()
    finally:
        worker.join()
    snap = sink.snapshot(include_samples=False)
    if snap['connection'] != previous:
        print(snap['connection'], flush=True)
    if snap['path']:
        print('会话文件：' + snap['path'], flush=True)
    return 1 if snap['error'] else 0


def main(argv=None):
    parser = argparse.ArgumentParser(description='ECG-H2 BLE 心电 / 呼吸 / 电池采集；默认打开本地 UI。')
    parser.add_argument('--cli', action='store_true', help='命令行采集模式（不打开 UI）')
    args = parser.parse_args(argv)
    if args.cli:
        return run_cli()
    try:
        from PyQt5 import QtWidgets
        app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv[:1])
        window = create_window()
        window.show()
        return app.exec_()
    except ImportError as error:
        print(readable_error(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
