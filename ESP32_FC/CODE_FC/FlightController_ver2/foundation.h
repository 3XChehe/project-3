#pragma once

#include <stdint.h>

enum class FlightState : uint8_t { Unknown, Landed, Takeoff, Fly, Landing };
enum class DataStatus : uint8_t { Unavailable, Valid, Stale, Error };

// Chưa nhận mẫu thật thì trạng thái luôn Unavailable; timestamp tính bằng microsecond.
struct SampleStatus {
  uint64_t timestamp_us = 0;
  uint32_t sequence = 0;
  DataStatus status = DataStatus::Unavailable;
};

// work_us không bao gồm cập nhật thống kê cuối và lời gọi delay.
struct TimingStats {
  uint64_t previous_start_us = 0;
  uint64_t period_us = 0;
  uint64_t min_period_us = 0;
  uint64_t max_period_us = 0;
  uint64_t work_us = 0;
  uint64_t max_work_us = 0;
  uint32_t cycles = 0;
  uint32_t work_overruns = 0;
  uint32_t deadline_misses = 0;
  uint32_t deadline_boundary = 0;
  uint32_t schedule_resets = 0;
  uint32_t publish_drops = 0;
  uint32_t stack_remaining_bytes = 0;
  bool has_previous_start = false;
  bool has_period = false;
};

// Yêu cầu Position Hold tách biệt với trạng thái thực sự được kích hoạt.
struct SystemSnapshot {
  bool armed = false;
  bool position_hold_requested = false;
  bool position_hold_active = false;
  FlightState flight_state = FlightState::Unknown;
  SampleStatus imu;
  SampleStatus baro;
  SampleStatus mtf;
  SampleStatus rc;
  TimingStats control;
};

inline void timing_start(TimingStats &stats, uint64_t now_us) {
  // Lần đầu chưa có mốc trước đó nên không tính chu kỳ.
  if (stats.has_previous_start) {
    stats.period_us = now_us - stats.previous_start_us;
    if (!stats.has_period || stats.period_us < stats.min_period_us) stats.min_period_us = stats.period_us;
    if (!stats.has_period || stats.period_us > stats.max_period_us) stats.max_period_us = stats.period_us;
    stats.has_period = true;
  }
  stats.has_previous_start = true;
  stats.previous_start_us = now_us;
  ++stats.cycles;
}

inline void timing_finish(TimingStats &stats, uint64_t now_us, uint64_t budget_us) {
  stats.work_us = now_us - stats.previous_start_us;
  if (stats.work_us > stats.max_work_us) stats.max_work_us = stats.work_us;
  if (stats.work_us > budget_us) ++stats.work_overruns;
}

template <typename Tick>
inline void timing_deadline(TimingStats &stats, Tick release_tick, Tick completion_tick, Tick period_ticks) {
  const Tick elapsed = static_cast<Tick>(completion_tick - release_tick);
  if (elapsed > period_ticks) ++stats.deadline_misses;
  else if (elapsed == period_ticks) ++stats.deadline_boundary;
}
