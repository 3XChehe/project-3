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
};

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

// Dữ liệu từ module MTF-01 (ToF + Optical Flow) theo chuẩn giao thức MSPv2
struct MtfData {
  float distance_m;            // khoảng cách ToF (mét)
  float distance_cm;           // khoảng cách ToF (cm)
  uint8_t range_quality;       // chất lượng ToF (0-255) từ gói 0x1F01 (MSP2_CMD_RANGEFINDER)
  int32_t flow_x_raw;          // Giữ nguyên int32_t theo chuẩn MSPv2 (không ép kiểu int16_t)
  int32_t flow_y_raw;          // Giữ nguyên int32_t theo chuẩn MSPv2 (không ép kiểu int16_t)
  uint8_t flow_quality;        // chất lượng Optical Flow (0-255) từ gói 0x1F02
  uint64_t last_range_time_us; // Timestamp microsecond của Range (esp_timer_get_time)
  uint64_t last_flow_time_us;  // Timestamp microsecond của Flow (esp_timer_get_time)
  float flow_dt_sec;           // Khoảng thời gian dt thực tế giữa 2 frame flow (giây)
  bool is_new_range;           // Cờ mẫu mới Rangefinder (0x1F01)
  bool is_new_flow;            // Cờ mẫu mới Optical Flow (0x1F02)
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

#endif
