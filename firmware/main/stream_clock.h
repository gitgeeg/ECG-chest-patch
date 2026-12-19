#pragma once
#include <stdbool.h>
#include <stdint.h>

/* UTC is a mapping of the free-running SYSTIMER, never a clock adjustment. */
bool stream_clock_sync(uint64_t mono_us, uint64_t utc_us);
uint64_t stream_clock_utc(uint64_t mono_us);
