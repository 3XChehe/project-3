// ============================================================================
//  DroneFC_CRSF_DShot - firmware bay ESP32 (FreeRTOS)
//  Dua tren ma nguon cua KyThuatUAV FC (Nguyen Van Quy)
//  Dieu chinh cho bo linh kien:
//    ESP32 WROOM32 38Pin + ICM-20602 + BMP388
//    Radiomaster RP3 ELRS (CRSF) + GOKU G55M 4in1 ESC (DShot600)
//    RS2205 2300KV + Khung 5" + Pin 3S 2200mAh
//
//  Nguon goc: KyThuatUAV FC - Copyright (C) 2026 Nguyen Van Quy
//  Chinh sua: Thich ung linh kien CRSF + DShot
//  License: GPL-3.0
// ============================================================================
#ifndef DRONEFC_TYPES_H
#define DRONEFC_TYPES_H

#include <stdint.h>
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
#include <driver/rmt.h>
#endif

// Các kiểu dữ liệu dùng chung phải nằm trong header, không để trong file .ino.
// Lý do: Arduino tự sinh prototype cho mọi hàm rồi chèn lên đầu sketch. Nếu
// một hàm có tham số kiểu struct mà struct đó khai báo trong .ino, prototype
// sẽ xuất hiện trước phần khai báo struct và trình biên dịch báo lỗi
// "was not declared in this scope". Đặt trong .h thì #include chạy trước,
// nên kiểu luôn được biết trước prototype.

// Trạng thái nội bộ của một bộ điều khiển PID
struct PidState {
  float prev_error;
  float integral;
};

// Cảm biến nào có mặt lúc khởi động
struct SensorPresent {
  bool imu;
  bool baro;
  bool esc_telem;
};

// Dữ liệu đo từ chân T của ESC (BLHeli_32 / KISS Telemetry)
struct EscTelemetryData {
  float    voltage_v;        // Điện áp pin (V)
  float    current_a;        // Dòng điện (A)
  uint16_t consumption_mah;  // Dung lượng đã dùng (mAh)
  int16_t  temperature_c;    // Nhiệt độ ESC (°C)
  uint32_t erpm;             // Electrical RPM
  uint32_t rpm;              // Vòng tua cơ học (RPM)
  bool     valid;            // Dữ liệu hợp lệ
  uint32_t last_update_ms;   // Thời điểm nhận mẫu gần nhất
};

void esc_telemetry_init();
bool esc_telemetry_get(EscTelemetryData *out);
uint32_t esc_telem_get_rx_bytes();
uint32_t esc_telem_get_ok_frames();
uint32_t esc_telem_get_crc_errs();
uint8_t  esc_telem_get_last_byte();
void     esc_telem_get_raw(uint8_t out[10]);

struct BaroSample {
  uint64_t sample_time_us;
  float altitude_m;
  float pressure_pa;
  float temperature_c;
  uint32_t sample_id;
  bool valid;
  bool reference_valid;
};

struct BaroTiming {
  uint32_t prev_work_us;
  uint32_t period_us;
  uint32_t work_overruns;
};

// Khung dữ liệu CRSF đã giải mã
struct CrsfChannels {
  uint16_t ch[16];    // 16 kênh, giá trị 172-1811 (CRSF native)
  bool     failsafe;  // true khi receiver báo failsafe
};

// Dữ liệu từ module MTF-01 (ToF + Optical Flow) theo giao thức MicoLink
// MicoLink goi 0x51: 1 frame chua dong thoi ca ToF va Optical Flow
// Don vi flow_vel: cm/s tai do cao 1m (cm/s @ 1m).
// Quy doi sang m/s: v_mps = (flow_vel / 100.0f) * height_m

struct MtfData {
  float distance_m;            // khoảng cách ToF (mét)
  float distance_cm;           // khoảng cách ToF (cm)
  uint8_t range_quality;       // chất lượng ToF (0-255) — strength trong MicoLink
  int16_t flow_x_raw;          // int16_t theo chuẩn MicoLink (cm/s @ 1m)
  int16_t flow_y_raw;          // int16_t theo chuẩn MicoLink (cm/s @ 1m)
  uint8_t flow_quality;        // chất lượng Optical Flow (0-255)
  uint64_t last_range_time_us; // Timestamp microsecond của Range (esp_timer_get_time)
  uint64_t last_flow_time_us;  // Timestamp microsecond của Flow (esp_timer_get_time)
  float flow_dt_sec;           // Khoảng thời gian dt thực tế giữa 2 frame (giây)
  bool is_new_range;           // Cờ mẫu mới ToF (trong gói MicoLink 0x51)
  bool is_new_flow;            // Cờ mẫu mới Optical Flow (trong gói MicoLink 0x51)
  bool flow_dt_warning;        // Cờ cảnh báo dt bất thường (<0.005s hoặc >0.1s)

  // Trường tương thích ngược & telemetry
  uint8_t strength;            // alias tương thích cho range_quality
  uint8_t precision;
  uint8_t tof_status;
  uint8_t flow_status;
  uint32_t sensor_time_ms;
  uint32_t frame_count;        // Tổng số frame nhận được
  uint32_t range_frame_count;  // Số frame Rangefinder nhận được
  uint32_t flow_frame_count;   // Số frame Optical Flow nhận được
  uint32_t error_count;
  bool distance_valid;         // ToF hợp lệ về tuổi mẫu và khoảng cách
};

enum FlowCompStatus : uint8_t {
  FLOW_COMP_WAIT = 0, FLOW_COMP_OK, FLOW_COMP_GAP, FLOW_COMP_DT,
  FLOW_COMP_QUALITY, FLOW_COMP_GYRO, FLOW_COMP_PROTOCOL, FLOW_COMP_STALE
};

struct FlowCompensation {
  uint64_t time_us;
  uint32_t frame_count;
  int16_t raw_x, raw_y;
  uint8_t quality;                     // Chất lượng ảnh camera quang lưu (0-255)
  uint8_t tof_strength;                // Cường độ tín hiệu phản xạ ToF (0-255)
  uint8_t status;
  bool velocity_experimental;
  float dt_s;
  float height_m;                      // Chiều cao ToF sử dụng khi tính m/s
  float flow_x_mps, flow_y_mps;        // Vận tốc đo từ camera quang lưu (m/s)
  float gyro_x_mps, gyro_y_mps;        // Vận tốc ảo do xoay góc IMU (m/s)
  float residual_x_mps, residual_y_mps;// Vận tốc tịnh tiến sau khi trừ bù Gyro (m/s)
  float velocity_x_mps, velocity_y_mps;// Vận tốc tại CG sau khi bù Lever Arm (m/s)
};

struct PositionShadowTelemetry {
  uint32_t reasons;
  uint8_t state;
  uint8_t control_state;
  uint8_t flight_phase;
  bool flow_height_allowed;
  bool requested;
  bool active;
  float x_m, y_m, target_x_m, target_y_m;
  float yaw_rad, roll_deg, pitch_deg;
};

#endif
