"""Run with python -m unittest discover -s pc -p test_ecg_selftest.py."""
import csv
import struct
import tempfile
import unittest
from unittest.mock import patch

import ecg_ble_rx as rx
import ecg_control as ctl


def wire(kind, payload):
    body = bytes((kind, len(payload))) + payload
    return b'\xa5\x5a' + body + rx.crc16(body).to_bytes(2, 'little')


def selftest(stream, attempts=1, mv=4073, version=1):
    payload = rx.SELFTEST_STRUCT.pack(version, attempts, mv, 1, 1, 1, 1, 1, 0x73, stream)
    return wire(rx.SELFTEST_TYPE, payload)


def imu(sequence, device_ts_us=1000):
    payload = rx.IMU_STRUCT.pack(sequence, device_ts_us, 10, 0xC0, 0x0D, 1, 2, 3, 4, 5, 6, -32768)
    return wire(5, payload)


class SelfTestProtocolTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.sink = rx.Sink(directory.name)
        self.addCleanup(self.sink.close)
        self.sink.set_connection('connected', connected=True)

    def test_no_drdy_then_recovery_with_imu_and_battery(self):
        first = selftest(3, attempts=2)
        self.assertEqual(len(first), 20)  # Fits default ATT MTU.
        self.sink.notification(first[:8])
        self.assertIsNone(self.sink.snapshot(False)['selftest'])
        self.sink.notification(first[8:] + imu(1))
        snapshot = self.sink.snapshot(False)
        self.assertEqual(snapshot['battery_mv'], 4073)
        self.assertTrue(snapshot['imu_fresh'])
        self.assertEqual(snapshot['samples'], 0)
        self.assertIn('未收到 DRDY', rx.cli_line(snapshot))
        self.assertIn('START 尝试 2 次', rx.cli_line(snapshot))

        recovered = selftest(6, attempts=3)
        self.sink.notification(recovered)
        self.sink.notification(recovered)  # Heartbeat updates freshness, no duplicate row.
        self.assertIn('正常：已收到 DRDY 和有效帧', rx.cli_line(self.sink.snapshot(False)))
        self.sink.close()
        with self.sink.log.path.open(encoding='utf-8-sig', newline='') as file:
            self.assertEqual(sum(row['record_type'] == 'SELFTEST' for row in csv.DictReader(file)), 2)

    def test_stale_and_reconnect(self):
        with patch.object(rx.time, 'monotonic', return_value=100):
            self.sink.notification(selftest(6))
            self.assertTrue(self.sink.snapshot(False)['selftest_fresh'])
        with patch.object(rx.time, 'monotonic', return_value=108):
            snapshot = self.sink.snapshot(False)
            self.assertIn('已过期', rx.selftest_lines(snapshot)[0])
            self.assertIsNone(snapshot['battery_mv'])
        self.sink.set_connection('disconnected')
        self.sink.set_connection('reconnected', connected=True)
        snapshot = self.sink.snapshot(False)
        self.assertIsNone(snapshot['selftest'])
        self.assertIn('等待', rx.selftest_lines(snapshot)[0])

    def test_invalid_payload_and_legacy_voltage(self):
        self.sink.notification(selftest(3, version=2))
        self.sink.notification(selftest(255))
        self.sink.notification(wire(rx.SELFTEST_TYPE, b'\x01'))
        self.assertEqual(self.sink.parser.malformed, 3)
        self.assertIsNone(self.sink.snapshot(False)['selftest'])
        status = rx.STATUS_STRUCT.pack(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4010, 0)
        self.sink.notification(wire(2, status))
        self.assertEqual(self.sink.snapshot(False)['battery_mv'], 4010)

    def test_starting_control_ack_does_not_require_drdy(self):
        header = ctl.REPLY_HEADER.pack(ctl.VERSION, ctl.START, 7, ctl.OK, ctl.STARTING, 0, 1, 7)
        registers = bytes(value for reg in ctl.REGISTERS[:7] for value in (reg.address, reg.default))
        replies = self.sink.notification(wire(3, header + registers))
        self.assertEqual(replies[0]['request_id'], 7)
        self.assertEqual(self.sink.snapshot(False)['device']['state'], ctl.STARTING)

    def test_missing_imu_and_bad_crc_are_distinct(self):
        self.sink.notification(imu(0xFFFFFFFF))
        self.sink.notification(selftest(6) + imu(0))
        damaged = bytearray(imu(1))
        damaged[-1] ^= 1
        self.sink.notification(damaged + imu(2))
        self.sink.notification(imu(2))  # Duplicate is not another sample or a gap.
        snapshot = self.sink.snapshot(False)
        self.assertEqual(snapshot['imu_samples'], 3)
        self.assertEqual(snapshot['imu_lost_packets'], 1)
        self.assertEqual(snapshot['crc_errors'], 1)
        self.assertEqual(snapshot['lost_blocks'], 0)

    def test_missing_ecg_blocks_with_interleaved_selftest(self):
        def data(sequence, blocks):
            header = struct.pack('<IIBBII', sequence, 1000, 0, blocks, 0, 0)
            return wire(4, header + bytes(blocks * rx.BLOCK_BYTES))

        self.sink.notification(data(10, 5) + selftest(6) + data(20, 2))
        snapshot = self.sink.snapshot(False)
        self.assertEqual(snapshot['lost_blocks'], 5)
        self.assertEqual(snapshot['samples'], 70)
        self.assertEqual(snapshot['crc_errors'], 0)  # Whole missing frames need not fail CRC.

    def test_combined_status_and_timed_imu(self):
        mono, utc = 2**32 + 10, 1760000000000000
        status = rx.STATUS_V2_STRUCT.pack(
            2, 3, 4073, 1, 1, 1, 1, 1, 0x73, 6, mono, utc,
            800, 6, 2, 3, 0xC00000, -20, 20, -30, 30, 1, 500, 0, 0,
            799, mono - 2000, 2, 4, 5)
        packet = wire(6, status)
        self.assertEqual(len(packet), 99)
        for offset in range(0, len(packet), 20):
            self.sink.notification(packet[offset:offset + 20])
        imu = rx.IMU_TIME_STRUCT.pack(15, mono, utc, 10, 0xC0, 0x0D, 1, 2, 3, 4, 5, 6, -32768)
        self.sink.notification(wire(5, imu))
        snap = self.sink.snapshot(False)
        self.assertEqual(snap['status']['bad_frames'], 5)
        self.assertEqual(snap['status']['last_anomaly_seq'], 799)
        self.assertEqual(snap['imu']['device_ts_us'], mono)
        self.assertEqual(snap['imu']['utc_us'], utc)

    def test_rate_change_gaps_and_per_sample_csv_time(self):
        mono, utc = 2**32 + 10, 1760000000000000
        def control(rate, rev):
            regs = bytes(x for r in ctl.REGISTERS for x in (r.address, rate if r.address == 1 else r.default))
            return wire(3, ctl.REPLY_HEADER.pack(1, ctl.QUERY, 0, ctl.OK, ctl.RUNNING, rev, rev, 8) + regs)
        def data(seq, count, base, rate, rev):
            head = rx.DATA_V3_HEADER.pack(seq, 0, 3, 0, count, 0, rev, rev, base, utc, rate)
            return wire(4, head + b''.join(struct.pack('<H', i * (1_000_000 // rate)) +
                                          b'\0\0\2\0\0\3' for i in range(count)))
        self.sink.notification(control(2, 0) + data(50, 10, mono, 500, 0))
        self.assertEqual(self.sink.snapshot(False)['resp_sps'], 50)
        self.sink.notification(control(0, 1) + data(61, 5, mono + 50000, 125, 1) +
                               data(66, 5, mono + 90000, 125, 1))
        snap = self.sink.snapshot()
        self.assertEqual((snap['ecg_sps'], snap['resp_sps'], snap['missing_edges']), (125, 12.5, 1))
        self.assertEqual(snap['ecg'][-1].mono_us, mono + 50000 + 9 * 8000)
        self.assertEqual(snap['resp'][-1].raw, 2)
        self.sink.close()
        with self.sink.log.path.open(encoding='utf-8-sig', newline='') as file:
            rows = [r for r in csv.DictReader(file) if r['record_type'] == 'SAMPLE']
        self.assertEqual(rows[1]['device_utc_us'], str(utc + 2000))
        self.assertEqual(rows[-1]['device_ts_us'], str(mono + 122000))
        self.assertEqual(rows[-1]['ads_sps'], '125')
        self.assertEqual(rows[-1]['ch1_raw'], '2')

    def test_rate_command(self):
        self.assertEqual(ctl.parse_cli_command('rate 1000'), (ctl.SET_REGISTERS, {1: 3}))
        with self.assertRaises(ValueError):
            ctl.parse_cli_command('rate 8000')


class ClockSyncTests(unittest.IsolatedAsyncioTestCase):
    async def test_chooses_lowest_rtt_and_writes_reference(self):
        class Client:
            i = 0
            async def read_gatt_char(self, key, *, use_cached):
                self.i += 1
                assert key == rx.CLOCK_UUID and not use_cached
                return (100_000 + self.i).to_bytes(8, 'little')
            async def write_gatt_char(self, key, value, *, response):
                assert key == rx.CLOCK_UUID and response
                self.written = struct.unpack('<QQ', value)
        client = Client()
        worker = rx.BleThread(rx.Sink())
        elapsed = [9_000_000, 3_000_000, 6_000_000, 5_000_000, 4_000_000]
        epoch_ns = 1760000000000000000
        with patch.object(rx.time, 'monotonic_ns', side_effect=[x for dt in elapsed for x in (0, dt)]), \
                patch.object(rx.time, 'time_ns', side_effect=[x for dt in elapsed for x in (epoch_ns, epoch_ns + dt)]):
            await worker.sync_clock(client)
        self.assertEqual(client.written, (100002, epoch_ns // 1000 + 1500))
        self.assertEqual(worker.sink.clock_sync['rtt_us'], 3000)


if __name__ == '__main__':
    unittest.main()
