#include "Timing.h"

// Static pointer to the system tick function
// static OsTicksFunctionPtr OsTicksFunction = 0;
OsTicksFunctionPtr OsTicksFunction = 0;

// Time offset to master. slave_clock - time_offset = master_clock
static int32_t time_offset = 0;

void RegisterClock(OsTicksFunctionPtr function_name) { OsTicksFunction = function_name; }

uint32_t GetCurrentCalibratedTimeUs() {
  return OsTicksFunction ? (GetCurrentTimeUs() + time_offset) : 0;
}

void UpdateTimeOffset(int32_t new_offset) {
  // TODO: Might do exponential averaging of offsets, but not necessary as of now
  time_offset = new_offset;
}

int32_t GetTimeOffset() { return time_offset; }

int32_t TimeDiff(uint32_t later, uint32_t earlier) { return (int32_t)(later - earlier); }

uint32_t ToHostTime(uint32_t device_time, int32_t offset) { return device_time + offset; }

uint32_t ToDeviceTime(uint32_t host_time, int32_t offset) { return host_time - offset; }