#pragma once

#include <stdint.h>

// Comment dòng này để tắt task in chẩn đoán định kỳ; lỗi khởi tạo vẫn được báo.
#define DEBUG_FOUNDATION

namespace config {
// M1 sau phải CW, M2 trước phải CCW, M3 sau trái CCW, M4 trước trái CW.
constexpr int esc_pins[4] = {27, 26, 25, 33};
// Các chân chỉ được khai báo; giai đoạn này chưa khởi tạo ngoại vi hay xuất ESC.
constexpr int imu_cs = 5;
constexpr int imu_sck = 18;
constexpr int imu_mosi = 23;
constexpr int imu_miso = 19;
constexpr int imu_led = 14;
constexpr int baro_sda = 21;
constexpr int baro_scl = 22;
constexpr uint8_t baro_address = 0x76;
constexpr int crsf_rx = 16;
constexpr int crsf_tx = 17;
constexpr int mtf_rx = 4;
constexpr int mtf_tx_reserved = 13;
constexpr uint32_t imu_spi_hz = 10000000;
constexpr uint32_t baro_i2c_hz = 400000;
constexpr uint32_t crsf_baud = 420000;
constexpr uint32_t mtf_baud = 115200;
constexpr uint32_t dshot_rate = 600000;
// Kênh CRSF đánh số từ 1; channel Position Hold chưa được gán.
constexpr uint8_t rc_roll = 1;
constexpr uint8_t rc_pitch = 2;
constexpr uint8_t rc_throttle = 3;
constexpr uint8_t rc_yaw = 4;
constexpr uint8_t rc_arm = 5;
// Offset theo firmware cũ, chỉ là giá trị tham chiếu chưa kiểm thử lại.
constexpr float acc_offset_x_g = 0.030745f;
constexpr float acc_offset_y_g = -0.00625f;
constexpr float acc_offset_z_g = 0.03507375f;
// Vector từ IMU đến MTF theo hệ thân: X tiến, Y phải, Z xuống; đơn vị mét.
constexpr float mtf_lever_x_m = 0.06666f;
constexpr float mtf_lever_y_m = 0.00175f;
constexpr float mtf_lever_z_m = 0.02173f;
// Chu kỳ thử nghiệm, chưa chứng nhận timing thực hoặc khả năng bay.
constexpr uint32_t control_period_ms = 2;
constexpr uint32_t rc_period_ms = 2;
constexpr uint32_t sensor_period_ms = 10;
constexpr uint32_t diagnostics_period_ms = 1000;
constexpr uint32_t stack_sample_cycles = 500;
constexpr uint32_t serial_baud = 500000;
}
