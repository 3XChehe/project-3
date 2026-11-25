#ifndef LANDING_DETECTOR_H
#define LANDING_DETECTOR_H

#include <math.h>
#include <stdint.h>

namespace landing_control {

enum class FlightPhase : uint8_t { landed = 0, flying = 1, landing = 2 };

struct LandingConfig {
  float flow_allow_on_m = 0.30f;
  float flow_allow_off_m = 0.25f;
  float land_tof_max_m = 0.15f;
  float landing_slew_per_s = 100.0f;
  int esc_min_armed = 900;
  int esc_max = 1600;
  int descend_thr_us = 1440;
  int abort_land_thr_us = 1560;
  int takeoff_thr_us = 1600;
  uint64_t descend_confirm_us = 100000ULL;
  uint64_t takeoff_confirm_us = 100000ULL;
  uint64_t land_tof_confirm_us = 300000ULL;
  uint64_t land_bottom_confirm_us = 500000ULL;
  uint64_t land_fallback_confirm_us = 1500000ULL;
};

struct LandingInput {
  bool armed;
  bool can_auto_rearm;
  bool rc_ok;
  bool alt_hold_active;
  bool failsafe;
  bool tof_valid;
  float tof_m;
  float vz_cms;
  float acc_earth_z_g;
  float roll_deg;
  float pitch_deg;
  float rate_roll_dps;
  float rate_pitch_dps;
  int throttle_us;
  int current_throttle;
  uint64_t now_us;
};

struct LandingOutput {
  FlightPhase phase = FlightPhase::landed;
  bool flow_height_allowed = false;
  bool entered_flying = false;
  bool entered_landed = false;
  float landing_throttle = 900.0f;
};

/**
 * @brief Quan ly pha bay (landed / flying / landing) cho MODE_ALT_HOLD va MODE_FAILSAFE.
 *
 * Bao gom hysteresis chieu cao ToF cho Optical Flow (>= 0.30m bat, < 0.25m tat),
 * che do giam ga muot khi ha canh (landing), xac nhan cham san (landed),
 * va cat canh lai (re-takeoff).
 */
class LandingDetector {
 public:
  explicit LandingDetector(const LandingConfig &cfg = LandingConfig()) : cfg_(cfg) {
    reset();
  }

  void reset() {
    phase_ = FlightPhase::landed;
    flow_height_allowed_ = false;
    landing_throttle_ = static_cast<float>(cfg_.esc_min_armed);
    last_us_ = 0;
    reset_timers();
  }

  LandingOutput update(const LandingInput &in) {
    LandingOutput out;
    float dt_s = 0.0f;
    if (last_us_ != 0 && in.now_us > last_us_) {
      dt_s = static_cast<float>(in.now_us - last_us_) * 1e-6f;
      if (dt_s > 0.1f) dt_s = 0.1f;
    }
    last_us_ = in.now_us;

    update_flow_height_gate(in.tof_valid, in.tof_m);

    if (!in.armed && !in.can_auto_rearm) {
      phase_ = FlightPhase::landed;
      landing_throttle_ = static_cast<float>(cfg_.esc_min_armed);
      reset_timers();
      out.phase = phase_;
      out.flow_height_allowed = flow_height_allowed_;
      out.landing_throttle = landing_throttle_;
      return out;
    }

    // Khi dang o che do khac (vd: MODE_ANGLE), dong bo pha bay theo can ga
    // de neu chuyen sang ALT_HOLD giua khong trung thi van o trang thai flying.
    if (!in.alt_hold_active) {
      reset_timers();
      phase_ = (in.armed && in.throttle_us > 1180) ? FlightPhase::flying : FlightPhase::landed;
      landing_throttle_ = clamp_throttle(static_cast<float>(in.current_throttle));
      out.phase = phase_;
      out.flow_height_allowed = flow_height_allowed_;
      out.landing_throttle = landing_throttle_;
      return out;
    }

    switch (phase_) {
      case FlightPhase::landed:
        handle_landed(in, out);
        break;
      case FlightPhase::flying:
        handle_flying(in, out);
        break;
      case FlightPhase::landing:
        handle_landing(in, dt_s, out);
        break;
    }

    out.phase = phase_;
    out.flow_height_allowed = flow_height_allowed_;
    out.landing_throttle = landing_throttle_;
    return out;
  }

  FlightPhase phase() const { return phase_; }
  bool flow_height_allowed() const { return flow_height_allowed_; }

 private:
  void reset_timers() {
    takeoff_since_us_ = 0;
    descend_since_us_ = 0;
    land_tof_since_us_ = 0;
    land_bottom_since_us_ = 0;
    land_fallback_since_us_ = 0;
  }

  void update_flow_height_gate(bool tof_valid, float tof_m) {
    if (!tof_valid || !isfinite(tof_m)) {
      flow_height_allowed_ = false;
      return;
    }
    if (tof_m >= cfg_.flow_allow_on_m) {
      flow_height_allowed_ = true;
    } else if (tof_m < cfg_.flow_allow_off_m) {
      flow_height_allowed_ = false;
    }
  }

  float clamp_throttle(float thr) const {
    const float lo = static_cast<float>(cfg_.esc_min_armed);
    const float hi = static_cast<float>(cfg_.esc_max);
    if (thr < lo) return lo;
    if (thr > hi) return hi;
    return thr;
  }

  static bool sustained(bool cond, uint64_t now_us, uint64_t &since_us, uint64_t req_us) {
    if (!cond) {
      since_us = 0;
      return false;
    }
    if (since_us == 0 || now_us < since_us) {
      since_us = now_us;
    }
    return (now_us - since_us) >= req_us;
  }

  bool is_attitude_quiet(const LandingInput &in) const {
    return isfinite(in.roll_deg) && isfinite(in.pitch_deg) &&
           isfinite(in.rate_roll_dps) && isfinite(in.rate_pitch_dps) &&
           fabsf(in.roll_deg) < 12.0f && fabsf(in.pitch_deg) < 12.0f &&
           fabsf(in.rate_roll_dps) < 15.0f && fabsf(in.rate_pitch_dps) < 15.0f;
  }

  void handle_landed(const LandingInput &in, LandingOutput &out) {
    landing_throttle_ = static_cast<float>(cfg_.esc_min_armed);
    const bool want_takeoff = !in.failsafe && in.rc_ok && (in.throttle_us >= cfg_.takeoff_thr_us);
    if (sustained(want_takeoff, in.now_us, takeoff_since_us_, cfg_.takeoff_confirm_us)) {
      phase_ = FlightPhase::flying;
      out.entered_flying = true;
      reset_timers();
    }
  }

  void handle_flying(const LandingInput &in, LandingOutput &out) {
    const bool near_ground = in.tof_valid && isfinite(in.tof_m) &&
                             in.tof_m >= 0.01f && in.tof_m < cfg_.flow_allow_on_m;
    const bool want_descend = in.failsafe || (in.rc_ok && in.throttle_us < cfg_.descend_thr_us);

    if (near_ground &&
        (in.failsafe || sustained(want_descend, in.now_us, descend_since_us_, cfg_.descend_confirm_us))) {
      phase_ = FlightPhase::landing;
      landing_throttle_ = clamp_throttle(static_cast<float>(in.current_throttle));
      reset_timers();
      return;
    }

    // Fallback khi mat ToF trong luc failsafe: tu chot landed neu ga da cham day va dung yen
    const bool fallback_idle = in.failsafe && !in.tof_valid &&
                               in.current_throttle <= (cfg_.esc_min_armed + 1) &&
                               isfinite(in.vz_cms) && fabsf(in.vz_cms) < 8.0f &&
                               isfinite(in.acc_earth_z_g) && fabsf(in.acc_earth_z_g) < 0.08f;
    if (sustained(fallback_idle, in.now_us, land_fallback_since_us_, cfg_.land_fallback_confirm_us)) {
      phase_ = FlightPhase::landed;
      landing_throttle_ = static_cast<float>(cfg_.esc_min_armed);
      out.entered_landed = true;
      reset_timers();
    }
  }

  void handle_landing(const LandingInput &in, float dt_s, LandingOutput &out) {
    // Huy ha canh ngay lap tuc neu nguoi lai day ga len vuot vung chet
    if (!in.failsafe && in.rc_ok && in.throttle_us > cfg_.abort_land_thr_us) {
      phase_ = FlightPhase::flying;
      out.entered_flying = true;
      reset_timers();
      return;
    }

    // Giam ga deu ve ESC_MIN_ARMED theo slew rate
    landing_throttle_ -= cfg_.landing_slew_per_s * dt_s;
    landing_throttle_ = clamp_throttle(landing_throttle_);

    // Nhanh 1: Xac nhan cham san bang ToF + Vz + do on dinh than may
    const bool tof_touchdown = in.tof_valid && isfinite(in.tof_m) &&
                               in.tof_m <= cfg_.land_tof_max_m &&
                               isfinite(in.vz_cms) && fabsf(in.vz_cms) < 12.0f &&
                               is_attitude_quiet(in);
    if (sustained(tof_touchdown, in.now_us, land_tof_since_us_, cfg_.land_tof_confirm_us)) {
      phase_ = FlightPhase::landed;
      landing_throttle_ = static_cast<float>(cfg_.esc_min_armed);
      out.entered_landed = true;
      reset_timers();
      return;
    }

    // Nhanh 2: Cham day ga (phong khi ToF bi che hoac sai so)
    const bool bottom_touchdown = (landing_throttle_ <= static_cast<float>(cfg_.esc_min_armed) + 1.0f) &&
                                  isfinite(in.vz_cms) && fabsf(in.vz_cms) < 8.0f &&
                                  isfinite(in.acc_earth_z_g) && fabsf(in.acc_earth_z_g) < 0.08f;
    if (sustained(bottom_touchdown, in.now_us, land_bottom_since_us_, cfg_.land_bottom_confirm_us)) {
      phase_ = FlightPhase::landed;
      landing_throttle_ = static_cast<float>(cfg_.esc_min_armed);
      out.entered_landed = true;
      reset_timers();
    }
  }

  LandingConfig cfg_;
  FlightPhase phase_ = FlightPhase::landed;
  bool flow_height_allowed_ = false;
  float landing_throttle_ = 900.0f;
  uint64_t last_us_ = 0;
  uint64_t takeoff_since_us_ = 0;
  uint64_t descend_since_us_ = 0;
  uint64_t land_tof_since_us_ = 0;
  uint64_t land_bottom_since_us_ = 0;
  uint64_t land_fallback_since_us_ = 0;
};

}  // namespace landing_control

#endif  // LANDING_DETECTOR_H
