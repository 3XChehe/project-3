// ============================================================================
//  DroneFC_CRSF_DShot — Vòng điều khiển chính
//
//  Dựa trên mã nguồn gốc: KyThuatUAV FC — Copyright (C) 2026 Nguyễn Văn Quý
//  License: GPL-3.0
// ============================================================================
// ============================================================================
//  control_task  —  core 1, 500Hz. Đây là vòng điều khiển chính.
//
//  Thứ tự mỗi vòng:
//     đọc IMU -> ước lượng góc -> gia tốc thẳng đứng -> KF độ cao
//     -> lệnh tay điều khiển -> arm/mode -> PID -> mixer -> xuất ESC
// ============================================================================

#include "flow_gyro_history.h"
#include "landing_detector.h"
#include "position_hold_shadow.h"
#include "position_hold_state.h"

// ---- Trạng thái đo được -----------------------------------------------------
float acc_x_g,  acc_y_g,  acc_z_g;          // gia tốc thân máy, đơn vị g
float rate_roll_dps, rate_pitch_dps, rate_yaw_dps;   // tốc độ góc, độ/giây
float roll_deg, pitch_deg;                  // góc nghiêng đã lọc
float acc_earth_z_g;                        // gia tốc thẳng đứng đã trừ trọng lực

// ---- Giá trị mong muốn ------------------------------------------------------
float roll_sp_deg, pitch_sp_deg;
float yaw_rate_sp_dps;
float climb_sp_cms;

// ---- Đầu ra bộ điều khiển ---------------------------------------------------
// u = tín hiệu điều khiển, ký hiệu chuẩn trong lý thuyết điều khiển
float u_roll, u_pitch, u_yaw;
int   u_throttle;

// ---- Đầu ra cuối cùng cho 4 ESC ---------------------------------------------
int esc_1, esc_2, esc_3, esc_4;
int esc_lim_lo = ESC_IDLE, esc_lim_hi = ESC_IDLE;

// ---- Trạng thái bay ---------------------------------------------------------
int  rc_ch[17];
bool rc_ok, rc_ok_prev;
bool armed = false;
int  flight_mode = MODE_ANGLE;

// Khởi tạo bằng 2 chứ không phải -1: nếu cắm nguồn lúc công tắc arm ĐANG bật,
// điều kiện "vừa vào nấc 2" sẽ không thoả, nên drone không tự arm ngay khi
// khởi động. Muốn arm phải gạt công tắc xuống rồi gạt lên lại.
int  arm_sw_prev = 2;

BaroSample baro_sample = {};
float baro_alt_m;
bool baro_is_new;
bool baro_healthy;
bool baro_correction_used;
uint32_t baro_age_us = UINT32_MAX;

// Dữ liệu cục bộ từ MTF-01 (chỉ để telemetry / log, không dùng điều khiển)
MtfData mtf_local = {};
uint32_t mtf_local_sample_ms = 0;
bool mtf_healthy = false;
FlowGyroHistory flow_gyro_history;
FlowCompensation flow_comp = {};
uint32_t flow_shadow_reasons = 0;
float flow_shadow_yaw_rate_dps = 0.0f;
MtfData flow_pending = {};
bool flow_has_pending = false;
TofDiagnostic tof_diagnostic;
TofAttitudeHistory tof_attitude_history;
PositionShadowTelemetry position_shadow_telemetry = {};
horizontal_imu_flow_estimator::Status imu_flow_shadow_telemetry = {};
position_hold_state::AttitudeTransition position_transition;
MtfData tof_pending = {};
bool tof_has_pending = false;

static landing_control::LandingConfig make_landing_config() {
  landing_control::LandingConfig cfg;
  cfg.flow_allow_on_m = FLOW_ALLOW_ON_M;
  cfg.flow_allow_off_m = FLOW_ALLOW_OFF_M;
  cfg.land_tof_max_m = LAND_TOF_MAX_M;
  cfg.landing_slew_per_s = LANDING_SLEW_PER_S;
  cfg.esc_min_armed = ESC_MIN_ARMED;
  cfg.esc_max = ESC_MAX;
  cfg.takeoff_thr_us = TAKEOFF_THR_US;
  return cfg;
}
landing_control::LandingDetector landing_detector(make_landing_config());
landing_control::LandingOutput landing_out = {};
bool auto_disarmed_landed = false;

unsigned long failsafe_start_ms;
uint32_t loop_period_us;

void tof_diagnostic_update(uint64_t now_us) {
  if (tof_has_pending && tof_pending.last_range_time_us <= now_us) {
    tof_diagnostic.update(tof_pending.last_range_time_us, tof_pending.range_frame_count,
                          tof_pending.error_count, tof_pending.distance_m,
                          tof_pending.range_quality, tof_pending.tof_status, now_us);
    float roll, pitch;
    bool attitude = tof_attitude_history.at(tof_pending.last_range_time_us, roll, pitch);
    tof_diagnostic.project(attitude ? roll : 0.0f, attitude ? pitch : 0.0f, attitude);
    tof_has_pending = false;
  }
  if (mtf_local.is_new_range) {
    if (tof_has_pending) tof_diagnostic.gap();
    tof_pending = mtf_local;
    tof_has_pending = true;
  }
  tof_diagnostic.expire(now_us);
}

static float median3f(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { b = c; }
  if (a > b) { b = a; }
  return b;
}

void flow_comp_process(const MtfData &frame) {
  static MtfData previous = {};
  static bool have_previous = false;
  static float flow_x_hist[2] = {0.0f, 0.0f};
  static float flow_y_hist[2] = {0.0f, 0.0f};
  static uint8_t flow_hist_count = 0;
  FlowCompensation result = {};
  result.time_us = frame.last_flow_time_us;
  result.frame_count = frame.flow_frame_count;
  result.raw_x = frame.flow_x_raw;
  result.raw_y = frame.flow_y_raw;
  result.quality = frame.flow_quality;
  result.tof_strength = frame.strength;
  result.status = FLOW_COMP_OK;

  // 1. Tinh khoang thoi gian dt giua 2 frame flow
  if (have_previous && frame.last_flow_time_us > previous.last_flow_time_us) {
    uint64_t dt_us = frame.last_flow_time_us - previous.last_flow_time_us;
    result.dt_s = dt_us * 1e-6f;
  } else {
    result.dt_s = (frame.flow_dt_sec > 0.0f) ? frame.flow_dt_sec : 0.01f;
  }

  // 2. Xac dinh chieu cao ToF h (met)
  const TofDiagnosticResult &range = tof_diagnostic.result();
  bool height_valid = (range.status == TOF_STABLE_EXPERIMENTAL && range.projection_available &&
                       range.time_us && range.time_us <= frame.last_flow_time_us &&
                       frame.last_flow_time_us - range.time_us <= TofDiagnostic::MAX_AGE_US &&
                       range.projected_m >= 0.01f);
  // Uu tien: Chieu cao chieu goc ToF -> Khoang cach ToF tho -> 1.0m (chuan hoa de test ban tinh khi mat ToF)
  float h = 1.0f;
  if (height_valid) {
    h = range.projected_m;
  } else if (range.raw_m >= 0.01f && range.raw_m <= 8.0f) {
    h = range.raw_m;
  } else if (frame.distance_m >= 0.01f && frame.distance_m <= 8.0f) {
    h = frame.distance_m;
  }
  result.height_m = h;

  // 3. Van toc quang luu MicoLink (cm/s @ 1m -> chia 100 de ra m/s @ 1m, roi nhan voi chieu cao h)
  // Loc Median 3 mau de loai bo xung nhieu gai (outlier) tu Optical Flow truoc khi tru Gyro
  const bool flow_seq_ok = have_previous &&
                           (frame.flow_frame_count - previous.flow_frame_count == 1) &&
                           (frame.error_count == previous.error_count);
  if (!flow_seq_ok) flow_hist_count = 0;
  const float fx_cur = (float)frame.flow_x_raw;
  const float fy_cur = (float)frame.flow_y_raw;
  float fx_med = fx_cur;
  float fy_med = fy_cur;
  if (flow_hist_count >= 2) {
    fx_med = median3f(flow_x_hist[0], flow_x_hist[1], fx_cur);
    fy_med = median3f(flow_y_hist[0], flow_y_hist[1], fy_cur);
    flow_x_hist[0] = flow_x_hist[1];
    flow_y_hist[0] = flow_y_hist[1];
    flow_x_hist[1] = fx_cur;
    flow_y_hist[1] = fy_cur;
  } else {
    flow_x_hist[flow_hist_count] = fx_cur;
    flow_y_hist[flow_hist_count] = fy_cur;
    ++flow_hist_count;
  }
  const float raw_x_1m = (fx_med - MTF_FLOW_BIAS_X_RAW) / 100.0f;
  const float raw_y_1m = (fy_med - MTF_FLOW_BIAS_Y_RAW) / 100.0f;
  const position_hold_shadow::FlowBody body_flow = position_hold_shadow::sensor_to_body(raw_x_1m, raw_y_1m);
  result.flow_x_mps = body_flow.forward * h * MTF_FLOW_SCALE;
  result.flow_y_mps = body_flow.right * h * MTF_FLOW_SCALE;

  // 4. Lay toc do goc Gyro dong bo (deg/s), co bu tre quang hoc/UART cua MTF-01
  float gyro_roll_dps = 0.0f, gyro_pitch_dps = 0.0f, gyro_yaw_dps = 0.0f;
  bool gyro_ok = false;
  if (have_previous && previous.last_flow_time_us < frame.last_flow_time_us) {
    if (previous.last_flow_time_us > MTF_FLOW_DELAY_US) {
      gyro_ok = flow_gyro_history.average(previous.last_flow_time_us - MTF_FLOW_DELAY_US,
                                          frame.last_flow_time_us - MTF_FLOW_DELAY_US,
                                          gyro_roll_dps, gyro_pitch_dps, gyro_yaw_dps);
    }
    if (!gyro_ok) {
      gyro_ok = flow_gyro_history.average(previous.last_flow_time_us, frame.last_flow_time_us,
                                          gyro_roll_dps, gyro_pitch_dps, gyro_yaw_dps);
    }
  }
  if (!gyro_ok) {
    // Fallback: lay truc tiep gia tri Gyro tuc thoi cua IMU
    gyro_roll_dps  = rate_roll_dps;
    gyro_pitch_dps = rate_pitch_dps;
    gyro_yaw_dps   = rate_yaw_dps;
  }

  // 5. Van toc ao do IMU xoay goc sinh ra tai chieu cao h (m/s)
  // Pitch rate (q) quanh truc Y gay ra van toc ao theo truc X: -q * h
  // Roll rate (p) quanh truc X gay ra van toc ao theo truc Y: +p * h
  float p = (gyro_roll_dps  * DEG_TO_RAD) * MTF_GYRO_X_SIGN;
  float q = (gyro_pitch_dps * DEG_TO_RAD) * MTF_GYRO_Y_SIGN;
  float r = (gyro_yaw_dps   * DEG_TO_RAD);
  result.gyro_x_mps = -q * h;
  result.gyro_y_mps =  p * h;

  // 6. Van toc tinh tien thuan sau khi tru thanh phan quay Gyro (m/s)
  result.residual_x_mps = result.flow_x_mps - result.gyro_x_mps;
  result.residual_y_mps = result.flow_y_mps - result.gyro_y_mps;

  // 7. Bu tru canh tay don (Lever Arm) tu mat MTF-01 ve trong tam drone (CG):
  float v_lever_x = (q * MTF_LEVER_Z_M) - (r * MTF_LEVER_Y_M);
  float v_lever_y = (r * MTF_LEVER_X_M) - (p * MTF_LEVER_Z_M);
  result.velocity_x_mps = result.residual_x_mps - v_lever_x;
  result.velocity_y_mps = result.residual_y_mps - v_lever_y;
  result.velocity_experimental = height_valid;

  // 8. Danh gia trang thai
  if (frame.flow_quality < 10) {
    result.status = FLOW_COMP_QUALITY;
  } else if (!gyro_ok) {
    result.status = FLOW_COMP_GYRO;
  } else {
    result.status = FLOW_COMP_OK;
  }

  uint32_t reasons = 0;
  if (!frame.flow_status || frame.flow_quality < 20) reasons |= 1U;
  if (!height_valid || !frame.tof_status) reasons |= 2U;
  if (!gyro_ok) reasons |= 4U;
  if (!have_previous || frame.flow_frame_count - previous.flow_frame_count != 1 ||
      frame.error_count != previous.error_count) reasons |= 8U;
  if (frame.flow_dt_warning || !isfinite(result.dt_s) || result.dt_s < 0.005f ||
      result.dt_s > 0.1f || (have_previous && frame.last_flow_time_us <= previous.last_flow_time_us)) reasons |= 16U;
  if (!isfinite(result.velocity_x_mps) || !isfinite(result.velocity_y_mps) ||
      !isfinite(gyro_yaw_dps)) reasons |= 32U;
  flow_shadow_reasons = reasons;
  flow_shadow_yaw_rate_dps = gyro_yaw_dps;
  previous = frame;
  have_previous = true;
  flow_comp = result;
}

void flow_comp_update(uint64_t gyro_time_us) {
  if (flow_has_pending && flow_pending.last_flow_time_us <= gyro_time_us) {
    flow_comp_process(flow_pending);
    flow_has_pending = false;
  }
  if (mtf_local.is_new_flow) {
    flow_pending = mtf_local;
    if (flow_pending.last_flow_time_us <= gyro_time_us) {
      flow_comp_process(flow_pending);
      flow_has_pending = false;
    } else {
      flow_has_pending = true;
    }
  }
  if (flow_comp.time_us && gyro_time_us > flow_comp.time_us &&
      gyro_time_us - flow_comp.time_us > 200000) {
    flow_comp.status = FLOW_COMP_STALE;
    flow_comp.velocity_experimental = false;
  }
}

static bool rc_position_stick_moving() {
  return (abs(rc_ch[CH_ROLL] - 1500) > 25) || (abs(rc_ch[CH_PITCH] - 1500) > 25);
}

void imu_flow_shadow_update(uint64_t now_us) {
  static horizontal_imu_flow_estimator::Estimator estimator;
  static uint64_t last_flow_us = 0;
  const horizontal_imu_flow_estimator::Imu imu = {
    now_us, acc_x_g, acc_y_g, acc_z_g, roll_deg * DEG_TO_RAD,
    pitch_deg * DEG_TO_RAD, rate_pitch_dps * DEG_TO_RAD, rate_yaw_dps * DEG_TO_RAD
  };
  horizontal_imu_flow_estimator::Flow flow = {};
  const horizontal_imu_flow_estimator::Flow *sample = nullptr;
  if (flow_comp.time_us && flow_comp.time_us != last_flow_us) {
    const TofDiagnosticResult &range = tof_diagnostic.result();
    const bool range_fresh = range.status == TOF_STABLE_EXPERIMENTAL &&
                             range.projection_available && range.time_us &&
                             now_us >= range.time_us && now_us - range.time_us <= 200000;
    flow.timestamp_us = flow_comp.time_us;
    flow.body_x_mps = flow_comp.velocity_x_mps;
    flow.body_y_mps = flow_comp.velocity_y_mps;
    flow.quality_ok = flow_shadow_reasons == 0 && flow_comp.velocity_experimental && range_fresh;
    sample = &flow;
    last_flow_us = flow_comp.time_us;
  }
  imu_flow_shadow_telemetry = estimator.update(imu, sample);
}

void position_shadow_update(uint64_t now_us) {
  static position_hold_shadow::Controller controller;
  static position_hold_state::StateMachine machine;
  static uint64_t last_processed_us = 0;
  const int requested_mode = rc_ch[CH_MODE] == 0 ? MODE_FOR_SW_0 :
                             rc_ch[CH_MODE] == 1 ? MODE_FOR_SW_1 : MODE_FOR_SW_2;
  const bool requested = armed && requested_mode == MODE_ALT_HOLD;
  uint32_t reasons = flow_shadow_reasons;
  const TofDiagnosticResult &range = tof_diagnostic.result();
  if (!flow_comp.time_us || now_us < flow_comp.time_us ||
      now_us - flow_comp.time_us > 200000) reasons |= 64U;
  if (range.status != TOF_STABLE_EXPERIMENTAL || !range.projection_available ||
      !range.time_us || now_us < range.time_us || now_us - range.time_us > 200000) reasons |= 2U;
  if (!requested || !rc_ok) reasons |= 128U;
  if (requested && flight_mode != MODE_ALT_HOLD) reasons |= 512U;
  if (!landing_out.flow_height_allowed ||
      landing_out.phase != landing_control::FlightPhase::flying) reasons |= 1024U;
  if (!isfinite(roll_deg) || !isfinite(pitch_deg) || !isfinite(rate_yaw_dps)) reasons |= 32U;
  const bool fresh = flow_comp.time_us && flow_comp.time_us != last_processed_us;
  const bool stick_moving = rc_position_stick_moving();
  position_hold_state::State state = machine.update(requested, reasons == 0, fresh, now_us);
  if (state == position_hold_state::State::active && !stick_moving && reasons == 0) {
    const bool use_imu_flow = imu_flow_shadow_telemetry.valid &&
                              isfinite(imu_flow_shadow_telemetry.vx_mps) &&
                              isfinite(imu_flow_shadow_telemetry.vy_mps) &&
                              isfinite(imu_flow_shadow_telemetry.yaw_rad);
    if (use_imu_flow || fresh) {
      double vx_body = flow_comp.velocity_x_mps;
      double vy_body = flow_comp.velocity_y_mps;
      double yaw_rate_rad_s = flow_shadow_yaw_rate_dps * DEG_TO_RAD;
      double dt_s = flow_comp.dt_s;
      if (use_imu_flow) {
        const double cy = cos(imu_flow_shadow_telemetry.yaw_rad);
        const double sy = sin(imu_flow_shadow_telemetry.yaw_rad);
        vx_body =  cy * imu_flow_shadow_telemetry.vx_mps + sy * imu_flow_shadow_telemetry.vy_mps;
        vy_body = -sy * imu_flow_shadow_telemetry.vx_mps + cy * imu_flow_shadow_telemetry.vy_mps;
        yaw_rate_rad_s = rate_yaw_dps * DEG_TO_RAD;
        dt_s = DT_CTRL;
      }
      position_hold_shadow::Input input = {
        true, vx_body, vy_body,
        yaw_rate_rad_s, dt_s,
        constrain(POSITION_PITCH_STICK_FORWARD_SIGN * (rc_ch[CH_PITCH] - 1500) / 500.0f, -1.0f, 1.0f),
        constrain((rc_ch[CH_ROLL] - 1500) / 500.0f, -1.0f, 1.0f),
        flow_comp.quality
      };
      if (controller.update(input).state == position_hold_shadow::State::invalid) {
        reasons |= 256U;
        state = machine.update(requested, false, false, now_us);
      }
    }
  }
  if (state != position_hold_state::State::active || stick_moving) {
    controller.reset();
  }
  if (fresh) last_processed_us = flow_comp.time_us;
  const position_hold_shadow::Output out = controller.output();
  position_shadow_telemetry.requested = requested;
  position_shadow_telemetry.active = state == position_hold_state::State::active;
  position_shadow_telemetry.control_state = static_cast<uint8_t>(state);
  position_shadow_telemetry.flight_phase = static_cast<uint8_t>(landing_out.phase);
  position_shadow_telemetry.flow_height_allowed = landing_out.flow_height_allowed;
  position_shadow_telemetry.reasons = reasons;
  position_shadow_telemetry.state = static_cast<uint8_t>(out.state);
  position_shadow_telemetry.x_m = out.x_m;
  position_shadow_telemetry.y_m = out.y_m;
  position_shadow_telemetry.target_x_m = out.target_x_m;
  position_shadow_telemetry.target_y_m = out.target_y_m;
  position_shadow_telemetry.yaw_rad = out.yaw_rad;
  position_shadow_telemetry.roll_deg = POSITION_ROLL_RIGHT_SIGN * out.roll_rad / DEG_TO_RAD;
  position_shadow_telemetry.pitch_deg = POSITION_PITCH_FORWARD_SIGN * out.pitch_rad / DEG_TO_RAD;
}

void control_task(void *parameter) {
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    static uint32_t t_prev_us = 0;
    uint32_t t_now_us = micros();
    loop_period_us = t_now_us - t_prev_us;
    t_prev_us = t_now_us;

    // ---------- 1. Cảm biến và ước lượng trạng thái ----------
    uint64_t sample_time_us = esp_timer_get_time();
    imu_update();
    acc_x_g        = imu_get_acc_x_g();
    acc_y_g        = imu_get_acc_y_g();
    acc_z_g        = imu_get_acc_z_g();
    rate_roll_dps  = imu_get_rate_roll_dps();
    rate_pitch_dps = imu_get_rate_pitch_dps();
    rate_yaw_dps   = imu_get_rate_yaw_dps();
    roll_deg       = imu_get_roll_deg();
    pitch_deg      = imu_get_pitch_deg();
    uint64_t gyro_time_us = esp_timer_get_time();
    flow_gyro_history.add(gyro_time_us, rate_roll_dps, rate_pitch_dps, rate_yaw_dps);
    tof_attitude_history.add(gyro_time_us, roll_deg, pitch_deg);

    // Gia tốc theo phương thẳng đứng của mặt đất, trừ đi 1g.
    float sr = sinf(roll_deg  * DEG_TO_RAD), cr = cosf(roll_deg  * DEG_TO_RAD);
    float sp = sinf(pitch_deg * DEG_TO_RAD), cp = cosf(pitch_deg * DEG_TO_RAD);
    acc_earth_z_g = -sp * acc_x_g + cp * sr * acc_y_g + cp * cr * acc_z_g - 1.0f;
    // Bias acc_earth_z duoc KF 3-state (altitude_kf.ino) tu uoc luong — khong can tru o day

    // KF độ cao
    baro_fetch_shared();
    mtf_fetch_shared();
    tof_diagnostic_update(gyro_time_us);
    flow_comp_update(gyro_time_us);
    imu_flow_shadow_update(gyro_time_us);
    baro_correction_used = alt_kf_update(baro_alt_m, acc_earth_z_g,
                                         baro_is_new && baro_healthy);

    // ---------- 2. Lệnh từ tay điều khiển ----------
    rc_ok_prev = rc_ok;
    rc_fetch_and_map();

    // ---------- 3. Arm / disarm ----------
    int previous_mode = flight_mode;
    bool was_armed = armed;
    if (rc_ok) {
      if (rc_ch[CH_ARM] != 2) {
        armed = false;
        auto_disarmed_landed = false;
      } else if (arm_sw_prev != 2 && rc_ch[CH_THROTTLE] < 1150) {
        armed = true;
        auto_disarmed_landed = false;
      }
      arm_sw_prev = rc_ch[CH_ARM];

      if      (rc_ch[CH_MODE] == 0) flight_mode = MODE_FOR_SW_0;
      else if (rc_ch[CH_MODE] == 1) flight_mode = MODE_FOR_SW_1;
      else                          flight_mode = MODE_FOR_SW_2;
      if (flight_mode == MODE_ALT_HOLD &&
          (!baro_healthy || !isfinite(alt_kf_get_altitude_cm()) ||
           !isfinite(alt_kf_get_climb_cms()) || !isfinite(alt_kf_get_acc_bias_cms2()))) {
        flight_mode = MODE_ANGLE;
      }

    } else if (armed && sensor_present.baro) {
      if (rc_ok_prev) failsafe_start_ms = millis();
      flight_mode = MODE_FAILSAFE;
      auto_disarmed_landed = false;
    } else {
      armed = false;
      auto_disarmed_landed = false;
    }

    if (flight_mode != MODE_ALT_HOLD) {
      auto_disarmed_landed = false;
    }

    if (armed) { esc_lim_lo = ESC_MIN_ARMED; esc_lim_hi = ESC_MAX; }
    else       { esc_lim_lo = ESC_IDLE;      esc_lim_hi = ESC_IDLE; pid_reset_all(); }

    // Hạ xong thì tự disarm
    if (!rc_ok && armed) {
      if (u_throttle < ESC_MIN_ARMED + 1 &&
          fabsf(alt_kf_get_climb_cms()) < 5.0f &&
          (millis() - failsafe_start_ms) > 2000) {
        armed = false;
      }
    }

    const TofDiagnosticResult &tof_res = tof_diagnostic.result();
    const uint64_t landing_now_us = esp_timer_get_time();
    const bool tof_for_landing = (tof_res.status == TOF_STABLE_EXPERIMENTAL || tof_res.status == TOF_CANDIDATE) &&
                                 tof_res.time_us != 0 && landing_now_us >= tof_res.time_us &&
                                 (landing_now_us - tof_res.time_us) <= TofDiagnostic::MAX_AGE_US &&
                                 isfinite(tof_res.median_m) && tof_res.median_m >= 0.01f;
    const float tof_m_for_landing = tof_res.projection_available ? tof_res.projected_m : tof_res.median_m;
    landing_control::LandingInput landing_in = {};
    landing_in.armed = armed;
    landing_in.can_auto_rearm = auto_disarmed_landed && rc_ok &&
                                (rc_ch[CH_ARM] == 2) && (flight_mode == MODE_ALT_HOLD);
    landing_in.rc_ok = rc_ok;
    landing_in.alt_hold_active = (flight_mode == MODE_ALT_HOLD || flight_mode == MODE_FAILSAFE);
    landing_in.failsafe = (flight_mode == MODE_FAILSAFE);
    landing_in.tof_valid = tof_for_landing;
    landing_in.tof_m = tof_m_for_landing;
    landing_in.vz_cms = alt_kf_get_climb_cms();
    landing_in.acc_earth_z_g = acc_earth_z_g;
    landing_in.roll_deg = roll_deg;
    landing_in.pitch_deg = pitch_deg;
    landing_in.rate_roll_dps = rate_roll_dps;
    landing_in.rate_pitch_dps = rate_pitch_dps;
    landing_in.throttle_us = rc_ch[CH_THROTTLE];
    landing_in.current_throttle = u_throttle;
    landing_in.now_us = landing_now_us;
    landing_out = landing_detector.update(landing_in);

    if (landing_out.entered_landed) {
      pid_reset_all();
      auto_disarmed_landed = (flight_mode == MODE_ALT_HOLD && rc_ok && rc_ch[CH_ARM] == 2);
      armed = false;
      esc_lim_lo = ESC_IDLE;
      esc_lim_hi = ESC_IDLE;
    }

    if (landing_out.entered_flying && auto_disarmed_landed &&
        rc_ok && rc_ch[CH_ARM] == 2 && flight_mode == MODE_ALT_HOLD) {
      armed = true;
      auto_disarmed_landed = false;
      esc_lim_lo = ESC_MIN_ARMED;
      esc_lim_hi = ESC_MAX;
    }

    position_shadow_update(landing_now_us);
    if (!armed || !rc_ok || flight_mode != MODE_ALT_HOLD ||
        landing_out.phase != landing_control::FlightPhase::flying) {
      position_transition.reset();
    }

    const bool switched_to_alt = armed && was_armed && previous_mode == MODE_ANGLE &&
                                 (flight_mode == MODE_ALT_HOLD || flight_mode == MODE_FAILSAFE);
    if (switched_to_alt || (armed && landing_out.entered_flying &&
                            (flight_mode == MODE_ALT_HOLD || flight_mode == MODE_FAILSAFE))) {
      float setpoint = flight_mode == MODE_FAILSAFE ? FAILSAFE_DESCENT_CMS : climb_sp_cms;
      int seed_thr = landing_out.entered_flying ? max(u_throttle, ESC_MIN_ARMED) : u_throttle;
      pid_climb_seed(seed_thr, alt_kf_get_climb_cms(), setpoint);
    }

    // ---------- 4. Bộ điều khiển ----------
    switch (flight_mode) {
      case MODE_ANGLE:
        if (u_throttle < 830) pid_bleed_integrators();
        mode_angle();
        break;
      case MODE_ALT_HOLD:
        mode_alt_hold();
        break;
      case MODE_FAILSAFE:
        mode_failsafe();
        break;
      default:
        mode_angle();
        break;
    }

    // ---------- 5. Mixer quad X — chuẩn Betaflight / GOKU G55M ---------------------
    // ESC GOKU G55M pad layout (nhìn từ trên, mũi hướng lên):
    //   M4(FL,CW)  ●───────● M2(FR,CCW)
    //              │       │
    //   M3(RL,CCW) ●───────● M1(RR,CW)
    //
    // Roll+  = nghiêng phải → tăng motor trái (M3,M4), giảm motor phải (M1,M2)
    // Pitch+ → tăng motor sau (M1,M3), giảm motor trước (M2,M4)
    // Yaw+   = xoay phải   → tăng CW (M1,M4), giảm CCW (M2,M3)
    esc_1 = u_throttle + u_yaw - u_roll + u_pitch;   // M1 rear-right  CW
    esc_2 = u_throttle - u_yaw - u_roll - u_pitch;   // M2 front-right CCW
    esc_3 = u_throttle - u_yaw + u_roll + u_pitch;   // M3 rear-left   CCW
    esc_4 = u_throttle + u_yaw + u_roll - u_pitch;   // M4 front-left  CW
    esc_clamp(esc_lim_lo, esc_lim_hi);

    if (!armed) { esc_1 = esc_2 = esc_3 = esc_4 = ESC_IDLE; }
    esc_write(esc_1, esc_2, esc_3, esc_4);

    telemetry_snapshot(sample_time_us);
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(PERIOD_CTRL_MS));
  }
}


// ============================================================================
//  Các chế độ bay
// ============================================================================

void mode_angle() {
  u_throttle = rc_ch[CH_THROTTLE] * 0.75f;
  u_roll  = pid_rate_roll (rate_roll_dps,  pid_tilt_roll (roll_deg,  roll_sp_deg));
  u_pitch = pid_rate_pitch(rate_pitch_dps, pid_tilt_pitch(pitch_deg, pitch_sp_deg));
  u_yaw   = pid_rate_yaw  (rate_yaw_dps,   yaw_rate_sp_dps);
}

void mode_alt_hold() {
  if (landing_out.phase == landing_control::FlightPhase::landed) {
    pid_reset_all();
    u_throttle = ESC_MIN_ARMED;
    u_roll = 0.0f;
    u_pitch = 0.0f;
    u_yaw = 0.0f;
    return;
  }
  if (landing_out.phase == landing_control::FlightPhase::landing) {
    position_transition.reset();
    u_throttle = static_cast<int>(landing_out.landing_throttle + 0.5f);
    if (u_throttle <= ESC_MIN_ARMED + 20) pid_bleed_integrators();
    u_roll  = pid_rate_roll (rate_roll_dps,  pid_tilt_roll (roll_deg,  roll_sp_deg));
    u_pitch = pid_rate_pitch(rate_pitch_dps, pid_tilt_pitch(pitch_deg, pitch_sp_deg));
    u_yaw   = pid_rate_yaw  (rate_yaw_dps,   yaw_rate_sp_dps);
    return;
  }
  const position_hold_state::AttitudeCommand manual = {roll_sp_deg, pitch_sp_deg};
  static position_hold_state::AttitudeCommand pos_smooth = {0.0f, 0.0f};
  const bool stick_moving = rc_position_stick_moving();
  position_hold_state::AttitudeCommand command = manual;
  if (stick_moving) {
    position_transition.reset();
    pos_smooth = manual;
  } else {
    const bool hold_engaged = armed && rc_ok && position_shadow_telemetry.active;
    if (hold_engaged) {
      const float a_pos = 0.10f;  // Lam muot nhe tin hieu IMU+Flow 500Hz
      pos_smooth.roll  = pos_smooth.roll  * (1.0f - a_pos) + position_shadow_telemetry.roll_deg  * a_pos;
      pos_smooth.pitch = pos_smooth.pitch * (1.0f - a_pos) + position_shadow_telemetry.pitch_deg * a_pos;
    } else {
      pos_smooth = manual;
    }
    command = position_transition.update(
        hold_engaged, manual, pos_smooth, 35.0f * DT_CTRL);
  }
  u_throttle = ESC_IDLE + pid_climb(alt_kf_get_climb_cms(), climb_sp_cms); //1150 thay cho ESC_IDLE
  u_roll  = pid_rate_roll (rate_roll_dps,  pid_tilt_roll (roll_deg,  command.roll));
  u_pitch = pid_rate_pitch(rate_pitch_dps, pid_tilt_pitch(pitch_deg, command.pitch));
  u_yaw   = pid_rate_yaw  (rate_yaw_dps,   yaw_rate_sp_dps);
}

void mode_failsafe() {
  if (landing_out.phase == landing_control::FlightPhase::landed) {
    pid_reset_all();
    u_throttle = ESC_MIN_ARMED;
    u_roll = 0.0f;
    u_pitch = 0.0f;
    u_yaw = 0.0f;
    return;
  }
  if (landing_out.phase == landing_control::FlightPhase::landing) {
    u_throttle = static_cast<int>(landing_out.landing_throttle + 0.5f);
    if (u_throttle <= ESC_MIN_ARMED + 20) pid_bleed_integrators();
  } else {
    u_throttle = ESC_IDLE + pid_climb(alt_kf_get_climb_cms(), FAILSAFE_DESCENT_CMS);
  }
  u_roll  = pid_rate_roll (rate_roll_dps,  pid_tilt_roll (roll_deg,  0));
  u_pitch = pid_rate_pitch(rate_pitch_dps, pid_tilt_pitch(pitch_deg, 0));
  u_yaw   = pid_rate_yaw  (rate_yaw_dps,   0);
}


// ============================================================================
//  Lấy dữ liệu dùng chung từ các task khác
// ============================================================================

void baro_fetch_shared() {
  baro_is_new = false;
  if (xSemaphoreTake(mtx_baro, 0) == pdTRUE) {
    baro_sample = shared_baro_sample;
    baro_is_new = shared_baro_new;
    shared_baro_new = false;
    xSemaphoreGive(mtx_baro);
  }
  baro_alt_m = baro_sample.altitude_m;
  uint64_t now_us = esp_timer_get_time();
  uint64_t age_us = baro_sample.valid ? now_us - baro_sample.sample_time_us : UINT64_MAX;
  baro_age_us = age_us > UINT32_MAX ? UINT32_MAX : (uint32_t)age_us;
  baro_healthy = sensor_present.baro && baro_sample.valid &&
                 baro_sample.reference_valid && age_us <= BARO_STALE_US;
}

void mtf_fetch_shared() {
  if (xSemaphoreTake(mtx_mtf, 0) == pdTRUE) {
    mtf_local = shared_mtf;
    mtf_local_sample_ms = shared_mtf_sample_ms;
    // Consume cờ mẫu mới: hạ cờ trong shared_mtf ngay sau khi control_task nhận dữ liệu
    shared_mtf.is_new_range = false;
    shared_mtf.is_new_flow = false;
    shared_mtf_range_new = false;
    shared_mtf_flow_new = false;
    xSemaphoreGive(mtx_mtf);
  } else {
    // Không lấy được mutex trong chu kỳ 2ms này: không có mẫu mới
    mtf_local.is_new_range = false;
    mtf_local.is_new_flow = false;
  }
  mtf_healthy = mtf_local.distance_valid &&
      uint32_t(millis() - mtf_local_sample_ms) <= 200U;
}

int rc_switch_position(int ch_value) {
  if      (ch_value > 900  && ch_value < 1100) return 0;
  else if (ch_value > 1400 && ch_value < 1600) return 1;
  else if (ch_value > 1900 && ch_value < 2100) return 2;
  else                                          return 0;
}

void rc_fetch_and_map() {
  static uint32_t rc_snapshot_ms = 0;
  if (xSemaphoreTake(mtx_rc, 0) == pdTRUE) {
    rc_ok = shared_rc_ok;
    rc_snapshot_ms = shared_rc_update_ms;
    for (int i = 1; i <= 16; i++) rc_ch[i] = shared_rc_ch[i];
    xSemaphoreGive(mtx_rc);
    for (int i = 5; i <= 8; i++) rc_ch[i] = rc_switch_position(rc_ch[i]);
  }
  if (uint32_t(millis() - rc_snapshot_ms) > 200U) rc_ok = false;

  const float a = 0.05f;
  roll_sp_deg     = roll_sp_deg     * (1 - a) + ( float(rc_ch[CH_ROLL]     - 1500) / (500.0f / LIM_TILT_DEG))        * a;
  pitch_sp_deg    = pitch_sp_deg    * (1 - a) + ( float(rc_ch[CH_PITCH]    - 1500) / (500.0f / LIM_TILT_DEG))        * a;
  yaw_rate_sp_dps = yaw_rate_sp_dps * (1 - a) + (-float(rc_ch[CH_YAW]      - 1500) / (500.0f / LIM_YAW_RATE_DPS))    * a;
  
  int thr_diff = rc_ch[CH_THROTTLE] - 1500;

  // Vùng chết ±60us (tương đương cần gạt từ -12 đến +12 trên EdgeTX):
  if (abs(thr_diff) < 60) {
    thr_diff = 0; // Nhích trong khoảng -12 đến +12: giữ nguyên cao độ tuyệt đối, không nhúc nhích ga
  } else if (thr_diff > 0) {
    thr_diff -= 60;
  } else {
    thr_diff += 60;
  }
  climb_sp_cms = climb_sp_cms * (1 - a) + ( float(thr_diff) / (440.0f / LIM_CLIMB_RATE_CMS) ) * a;
  
  //climb_sp_cms    = climb_sp_cms    * (1 - a) + ( float(rc_ch[CH_THROTTLE] - 1500) / (500.0f / LIM_CLIMB_RATE_CMS))  * a;
}

void esc_clamp(int lo, int hi) {
  if (esc_1 < lo) esc_1 = lo;  if (esc_1 > hi) esc_1 = hi;
  if (esc_2 < lo) esc_2 = lo;  if (esc_2 > hi) esc_2 = hi;
  if (esc_3 < lo) esc_3 = lo;  if (esc_3 > hi) esc_3 = hi;
  if (esc_4 < lo) esc_4 = lo;  if (esc_4 > hi) esc_4 = hi;
}

void telemetry_snapshot(uint64_t sample_time_us) {
  if (xSemaphoreTake(mtx_tlm, 0) != pdTRUE) return;

  tlm_sample_time_us = sample_time_us;

  tlm_roll_deg     = roll_deg;      tlm_pitch_deg    = pitch_deg;
  tlm_roll_sp_deg  = roll_sp_deg;   tlm_pitch_sp_deg = pitch_sp_deg;

  tlm_rate_roll_dps  = rate_roll_dps;
  tlm_rate_pitch_dps = rate_pitch_dps;
  tlm_rate_yaw_dps   = rate_yaw_dps;
  tlm_rate_roll_sp_dps  = pid_tilt_roll_output();
  tlm_rate_pitch_sp_dps = pid_tilt_pitch_output();

  tlm_alt_cm       = alt_kf_get_altitude_cm();
  tlm_climb_cms    = alt_kf_get_climb_cms();
  tlm_climb_sp_cms = climb_sp_cms;
  tlm_baro_alt_cm  = baro_alt_m * 100.0f;
  tlm_baro_sample = baro_sample;
  tlm_baro_age_us = baro_age_us;
  tlm_baro_healthy = baro_healthy;
  tlm_baro_correction_used = baro_correction_used;
  tlm_acc_earth_z_g = acc_earth_z_g;
  tlm_acc_bias_cms2 = alt_kf_get_acc_bias_cms2();
  tlm_acc_corrected_cms2 = acc_earth_z_g * 981.0f - tlm_acc_bias_cms2;

  tlm_acc_x_g = acc_x_g;  tlm_acc_y_g = acc_y_g;  tlm_acc_z_g = acc_z_g;

  for (int i = 1; i <= 16; i++) tlm_rc_ch[i] = rc_ch[i];
  tlm_esc[1] = esc_1;  tlm_esc[2] = esc_2;  tlm_esc[3] = esc_3;  tlm_esc[4] = esc_4;

  tlm_flight_mode = flight_mode;
  tlm_armed       = armed;
  tlm_rc_ok       = rc_ok;
  tlm_loop_us     = loop_period_us;

  tlm_mtf = mtf_local;
  tlm_flow_comp = flow_comp;
  tlm_tof_diagnostic = tof_diagnostic.result();
  tlm_position_shadow = position_shadow_telemetry;
  tlm_imu_flow_shadow = imu_flow_shadow_telemetry;
  tlm_mtf_valid = mtf_healthy;
  tlm_mtf_sample_ms = mtf_local_sample_ms;

  xSemaphoreGive(mtx_tlm);
}
