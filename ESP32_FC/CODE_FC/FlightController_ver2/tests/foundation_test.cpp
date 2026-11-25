#include "../foundation.h"
#include "../config.h"
#include <cassert>

int main() {
  SystemSnapshot snapshot;
  assert(!snapshot.armed && !snapshot.position_hold_requested && !snapshot.position_hold_active);
  assert(snapshot.flight_state == FlightState::Unknown);
  assert(snapshot.imu.status == DataStatus::Unavailable);
  assert(snapshot.baro.status == DataStatus::Unavailable);
  assert(snapshot.mtf.status == DataStatus::Unavailable);
  assert(snapshot.rc.status == DataStatus::Unavailable);
  assert(config::esc_pins[0] == 27 && config::esc_pins[1] == 26);
  assert(config::esc_pins[2] == 25 && config::esc_pins[3] == 33);

  timing_start(snapshot.control, 1000);
  assert(snapshot.control.period_us == 0 && snapshot.control.cycles == 1);
  timing_finish(snapshot.control, 1100, 2000);
  assert(snapshot.control.work_us == 100 && snapshot.control.work_overruns == 0);
  timing_start(snapshot.control, 3000);
  assert(snapshot.control.period_us == 2000 && snapshot.control.min_period_us == 2000);
  assert(snapshot.control.max_period_us == 2000);
  timing_finish(snapshot.control, 5001, 2000);
  assert(snapshot.control.work_overruns == 1 && snapshot.control.max_work_us == 2001);
  timing_start(snapshot.control, 7000);
  assert(snapshot.control.period_us == 4000 && snapshot.control.max_period_us == 4000);

  TimingStats rollover;
  timing_start(rollover, 100);
  rollover.cycles = UINT32_MAX;
  timing_start(rollover, 2100);
  assert(rollover.cycles == 0 && rollover.min_period_us == 2000);
  timing_start(rollover, 5100);
  assert(rollover.period_us == 3000 && rollover.min_period_us == 2000);
  assert(rollover.max_period_us == 3000);
  timing_finish(rollover, 7100, 2000);
  assert(rollover.work_overruns == 0);

  TimingStats deadlines;
  timing_deadline(deadlines, uint32_t(100), uint32_t(101), uint32_t(2));
  assert(deadlines.deadline_misses == 0 && deadlines.deadline_boundary == 0);
  timing_deadline(deadlines, uint32_t(100), uint32_t(102), uint32_t(2));
  assert(deadlines.deadline_misses == 0 && deadlines.deadline_boundary == 1);
  timing_deadline(deadlines, uint32_t(100), uint32_t(103), uint32_t(2));
  assert(deadlines.deadline_misses == 1);
  timing_deadline(deadlines, UINT32_MAX - uint32_t(1), uint32_t(1), uint32_t(2));
  assert(deadlines.deadline_misses == 2);
  timing_deadline(deadlines, uint32_t(103), uint32_t(104), uint32_t(2));
  assert(deadlines.deadline_misses == 2 && deadlines.deadline_boundary == 1);
}
