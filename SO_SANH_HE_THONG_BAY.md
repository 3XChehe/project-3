# Phân tích & So sánh Hệ thống Bay: `ESP32-Flight-Controller-Drone` vs `ESP32_FC`

Tài liệu này tổng hợp phân tích kiến trúc phần cứng, vòng lặp thực thi, lọc nhiễu, kết hợp cảm biến (Sensor Fusion) và logic điều khiển của dự án mới clone (`ESP32-Flight-Controller-Drone`) và đối chiếu trực tiếp với dự án hiện tại (`ESP32_FC` — tập trung vào bản `CODE_FC/DroneFC_CRSF_DShot_ManualAcc`).

---

## 1. Kiến trúc tổng thể & Luồng xử lý (Sơ đồ)

### 1.1. Dự án clone: `ESP32-Flight-Controller-Drone` (Single-loop 250 Hz)

```mermaid
flowchart LR
    subgraph LOOP["Single Arduino loop() - 250 Hz (busy-wait 4 ms)"]
        direction TB
        RC["CRSF UART2 921600 baud (khong CRC, khong Failsafe)"]
        IMU["MPU6050 I2C 400kHz (DLPF ~10Hz)"]
        MTF["MTF-02P MAVLink UART0 (trung USB Serial)"]
        BMP["BMP280 I2C 5Hz (Poll 200ms)"]

        IMU --> COMP["Complementary Filter (tau = 6s, clamp +-20 deg)"]
        IMU --> YAWINT["Yaw Gyro Integration (khong wrap)"]

        MTF --> ALTSW["Alt Switch (Uu tien LiDAR -> Fallback BMP280)"]
        BMP --> ALTSW

        MTF --> FLOWRAW["Optical Flow * h / 11.4 (Khong bu Gyro)"]

        COMP --> ATTPID["Cascaded Angle -> Rate PID (R/P)"]
        YAWINT --> YAWPID["Cascaded Angle -> Rate PID (Yaw)"]
        ALTSW --> ALTPID["Alt Hold: Outer P -> Inner PI"]
        FLOWRAW --> PHPID["Pos Hold: Velocity PI (+-8 deg)"]

        RC --> ATTPID
        PHPID --> ATTPID

        ATTPID --> MIX["Quad-X Mixer (Clamp cung 1140..1999)"]
        YAWPID --> MIX
        ALTPID --> MIX
        MIX --> DSHOT["DShot300 (DShotRMT)"]
    end

    LOOP -.->|"40 Hz"| BLE["BLE UART (OpticalFlowADE) -> Python Monitor"]
```

### 1.2. Dự án của bạn: `ESP32_FC` / `DroneFC_CRSF_DShot_ManualAcc` (FreeRTOS 500 Hz)

```mermaid
flowchart LR
    subgraph CORE0["Core 0 - Background Tasks"]
        RCT["rc_task (500 Hz): CRSF UART2 420k + CRC + Telemetry"]
        BAROT["baro_task (100 Hz): BMP388 I2C (50Hz DRDY) + MTF-01 MicoLink UART1"]
        ESCT["esc_telemetry_task (50 Hz): KISS/BLHeli32 SoftSerial"]
    end

    subgraph CORE1["Core 1 - control_task (500 Hz, vTaskDelayUntil 2 ms)"]
        direction TB
        IMU2["ICM-20602 SPI 10MHz (DLPF 0x06/0x05)"]
        KF1D["Kalman 1D (Roll / Pitch)"]
        ALTKF["Altitude KF 3-state (z, vz, acc_bias)"]
        TOFD["TofDiagnostic (Median 5 + Spread + Chieu goc)"]
        FLOWC["Flow Comp (Median 3 + Tre 15ms + Bu Gyro + Lever-arm)"]
        IMUF["HorizontalImuFlowEstimator (Shadow 500Hz)"]

        IMU2 --> KF1D
        IMU2 --> ALTKF
        BAROT -->|"mtx_baro"| ALTKF
        BAROT -->|"mtx_mtf"| TOFD
        BAROT -->|"mtx_mtf"| FLOWC
        IMU2 -->|"FlowGyroHistory"| FLOWC
        FLOWC --> IMUF

        TOFD --> LAND["LandingDetector (landed / flying / landing)"]
        ALTKF --> LAND
        FLOWC --> POSCTRL["Position Hold: Outer P (Pos) -> Inner PI (Vel)"]
        POSCTRL -->|"AttitudeTransition + EMA"| ATT2["Cascaded Tilt -> Rate PID (R/P)"]
        KF1D --> ATT2
        IMU2 --> YAW2["Rate PID (Yaw)"]
        ALTKF --> CLIMB["Climb PI (pid_step_climb + seed)"]
        RCT -->|"mtx_rc + Failsafe 200ms"| LAND

        ATT2 --> MIX2["Quad-X Mixer (900..1600)"]
        YAW2 --> MIX2
        CLIMB --> MIX2
        LAND --> CLIMB
        MIX2 --> DSHOT2["DShot600 (4 kenh RMT)"]
    end
```

---

## 2. Chi tiết hệ thống bay của `ESP32-Flight-Controller-Drone`

Mã nguồn nằm gọn trong [Anglemode_flightcontrollerModified.ino](file:///D:/Drone/ESP32-Flight-Controller-Drone/Anglemode_flightcontrollerModified.ino) và công cụ giám sát BLE [optical_flow_bmp280_monitor.py](file:///D:/Drone/ESP32-Flight-Controller-Drone/optical_flow_bmp280_monitor.py).

### 2.1. Phần cứng & Vòng lặp thực thi
* **MCU**: ESP32 WROOM-32.
* **Cảm biến**:
  * **IMU**: MPU6050 qua I2C `0x68` (400 kHz), cấu hình `±500 °/s` (chia `65.5`) và `±8 g` (chia `4096`).
  * **Barometer**: BMP280 qua I2C `0x76`, đọc ở tần số **5 Hz** (`samplePeriodMs = 200`).
  * **Optical Flow + LiDAR**: MTF-02P dùng giao thức **MAVLink** qua **UART0** (GPIO3/GPIO1, 115200 baud).
  * **RC Receiver**: ELRS/CRSF qua UART2 (GPIO16/GPIO17, **921600 baud**).
  * **ESC**: 4× **DShot300** qua thư viện `DShotRMT` (GPIO 33, 32, 25, 26).
  * **Telemetry**: BLE Nordic UART (`OpticalFlowADE`) phát 40 Hz cho app Python Tkinter + Matplotlib.
* **Timing**: Chạy single-loop Arduino ở **250 Hz** (`t = 0.004f`). Cuối `loop()` dùng busy-wait `while (micros() - LoopTimer < 4000) {}`.

### 2.2. Lọc nhiễu & Hiệu chuẩn (Filtering & Calibration)
* **DLPF phần cứng**:
  * MPU6050 ghi `0x1A = 0x05` (DLPF ~10 Hz) — lưu ý: họ ghi lại các thanh ghi cấu hình MPU6050 ở mỗi vòng lặp 250 Hz.
  * BMP280 dùng oversampling `SAMPLING_X16` (áp suất), `SAMPLING_X2` (nhiệt độ), `FILTER_X16`, `STANDBY_MS_125`.
* **LPF phần mềm**:
  * **Gyro / Accel / D-term**: **Không có** bộ lọc phần mềm.
  * **BMP280**: EMA $\alpha = 0.05$ cho độ cao, $\alpha = 0.10$ cho `Vz`, và $\alpha = 0.02$ bù trôi áp suất mặt đất khi disarmed.
  * **MTF-02P**: EMA $\alpha = 0.20$ cho khoảng cách LiDAR, $\alpha = 0.10$ cho `Vz`, $\alpha = 0.15$ cho vận tốc Flow XY, và lọc tiếp $\alpha = 0.05$ cho `phVelX/Y`.
  * **Notch filter**: Không có.
* **Calibration**: Lúc `setup()`, lấy 2000 mẫu MPU6050 (delay 1 ms/mẫu) để tính bias gyro và offset accel (`Z - 1.0f`), và lấy 32 mẫu BMP280 làm mốc cao độ 0.

### 2.3. Kết hợp cảm biến (Sensor Fusion)
* **Roll & Pitch**: **Complementary Filter** (`tau = 6.0f`, `alpha = tau / (tau + dt)`), kẹp kết quả trong `[-20°, 20°]`. (Code Kalman 1D cũ đã bị comment bỏ).
* **Yaw**: Tích phân thuần từ `RateYaw * dt`, không có magnetometer và không wrap góc `[-180, 180]`.
* **Độ cao & Vz**: **Không fuse** dữ liệu giữa cảm biến. Dùng cơ chế **chuyển mạch ưu tiên**: lấy LiDAR MTF-02P làm chính (đạo hàm sai phân `ofDistanceCm` ra `ofVelocityZ`), chỉ chuyển sang BMP280 khi LiDAR mất tín hiệu. Biến `imuVertAccelNetG` được tính nhưng không dùng.
* **Vận tốc ngang**: Tính thô `rawVx = (flow_x * scaleH) / 11.4f` khi `ofQuality > 40`. **Không có bù góc quay gyro**, không bù lever-arm, không tích phân thành vị trí.

### 2.4. Logic điều khiển & Hạn chế/Bug tiềm ẩn
* **PID Attitude**: **Cascaded Angle -> Rate** cho cả Roll, Pitch và Yaw (`PAngle=2, IAngle=0.2, DAngle=0.05` -> `PRate=1.1, IRate=1.5, DRate=0.0005`; Yaw `PAngleYaw=2, IAngleYaw=0.1` -> `PRateYaw=4, IRateYaw=0.3, DRateYaw=0.005`). Tích phân hình thang, D-on-error, anti-windup kiểu **clamp cứng** `[-400, 400]`.
* **Alt Hold**: Outer P (`0.6`) -> `desiredClimbRate` (`±200 cm/s`) -> Inner PI (`P=1.0, I=0.25`) -> `throttleCorrection` (`±220 PWM`).
* **Position Hold**: Velocity PI (`P=0.04, I=0.006`) khi Alt Hold active & flow hợp lệ, xuất góc bù `±8°` cộng thẳng vào `DesiredAngle`.
* **Các lỗi/rủi ro lớn trong code clone**:
  1. **Không có Failsafe & không check CRC CRSF**: Mất sóng ELRS thì `ReceiverValue[]` giữ nguyên giá trị cuối, nguy cơ flyaway.
  2. **Không thể Disarm trên không**: Điều kiện disarm bắt buộc `ReceiverValue[2] < 1200`; khi đang bay hoặc bật Alt Hold, gạt công tắc CH5 không tắt motor được.
  3. **Xung đột UART0**: MTF-02P dùng UART0 (GPIO1/3) trùng với cổng USB `Serial` debug.
  4. **Flow thiếu bù Gyro & không reset khi Disarm**: Drone nghiêng sẽ làm optical flow đọc nhầm vận tốc tịnh tiến; `posHoldIntX/Y` không được reset khi disarm.
  5. **I-term windup trên mặt đất**: Đã arm nhưng chưa cất cánh thì toàn bộ PID vẫn tích phân.

---

## 3. Bảng so sánh chi tiết với `ESP32_FC` (`DroneFC_CRSF_DShot_ManualAcc`)

| Tiêu chí | `ESP32-Flight-Controller-Drone` (Clone) | `ESP32_FC` (`DroneFC_CRSF_DShot_ManualAcc`) |
| :--- | :--- | :--- |
| **MCU & Kiến trúc** | ESP32 WROOM-32, Single-loop Arduino **250 Hz** (busy-wait) | ESP32 WROOM-32, **FreeRTOS đa nhân**: `control_task` 500 Hz (Core 1), `rc_task` 500 Hz (Core 0), `baro_task` 100 Hz (Core 0), `esc_telemetry` 50 Hz |
| **IMU & Bus** | MPU6050 qua **I2C 400 kHz** (`±500 dps`, `±8g`) | **ICM-20602** qua **SPI 10 MHz** (`±2000 dps`, `±16g`) |
| **Barometer** | BMP280 I2C, đọc **5 Hz** | **BMP388** I2C 400 kHz, ODR **50 Hz**, IIR phần cứng |
| **Optical Flow / ToF** | MTF-02P (MAVLink) qua **UART0** (trùng USB) | **MTF-01** (MicoLink `0x51`) qua **UART1** (GPIO4/13) |
| **RC & Telemetry** | CRSF 921600 baud (1 chiều, **không CRC, không Failsafe**) | CRSF 420000 baud (**có CRC**, timeout 200ms, LQ=0 check, **telemetry 2 chiều**) |
| **ESC Protocol** | DShot300 (`DShotRMT`) | **DShot600** (4 kênh RMT 80MHz) + **ESC Telemetry** (BLHeli32/KISS 25 Hz) |
| **Lọc nhiễu IMU** | DLPF ~10 Hz (ghi lại mỗi chu kỳ), không LPF phần mềm | DLPF phần cứng (`0x06`/`0x05`), EMA làm mượt stick (`0.05`) và pos-hold (`0.04`) |
| **Lọc nhiễu Flow/ToF** | Chỉ dùng EMA thuần (`0.20` dist, `0.15` flow, `0.05` vel) | **Median 5 + spread check + chiếu góc nghiêng** (ToF); **Median 3** (Flow); **LPF thích nghi theo `flow_quality`** (`tau` 45–90 ms) |
| **Notch Filter** | Không | Không |
| **Attitude Estimation** | Complementary Filter (`tau = 6.0s`), clamp `[-20°, 20°]` | **Kalman 1D** độc lập Roll/Pitch ở 500 Hz (`imu_kalman_1d`) |
| **Altitude Estimation** | **Không fuse** (chuyển mạch ưu tiên LiDAR -> Baro) | **Kalman Filter 3 trạng thái** `[z, vz, acc_bias]` (predict AccZ 500 Hz, correct BMP388 50 Hz) |
| **Flow Compensation** | Không bù gyro, không bù trễ, không bù lever-arm | **Bù trễ 15 ms** (`FlowGyroHistory`), **bù quay gyro**, **bù cánh tay đòn** (`MTF_LEVER_X/Y/Z`), thêm `HorizontalImuFlowEstimator` shadow |
| **Attitude PID** | Cascaded Angle->Rate (R/P/Y), clamp cứng `±400` | Cascaded Tilt->Rate (R/P), Rate (Yaw). **Conditional integration** anti-windup, `pid_bleed` giảm I khi ga thấp |
| **Alt Hold & Hạ cánh** | Outer P -> Inner PI. Không có logic hạ cánh tự động | PI tốc độ leo (`pid_step_climb` + `pid_climb_seed`), tích hợp **`LandingDetector`** tự hạ cánh & tự disarm khi chạm sàn |
| **Position Hold** | Velocity PI cộng thẳng góc đặt | Cascaded **P vị trí -> PI vận tốc**, `AttitudeTransition` slew mượt, hysteresis ToF (`0.25–0.30m`) |
| **Failsafe & Arming** | Không failsafe; disarm bị khóa nếu ga >= 1200 | **MODE_FAILSAFE** tự hạ `-20 cm/s` (hoặc disarm ngay nếu thiếu baro); chống tự arm khi bật nguồn |

---

## 4. So sánh luồng xử lý Optical Flow & Độ cao

```mermaid
flowchart TB
    subgraph CLONE["ESP32-Flight-Controller-Drone"]
        direction LR
        C_MTF["MTF-02P (MAVLink)"] --> C_EMA["EMA alpha=0.15"] --> C_RAW["flow * h / 11.4"] --> C_VEL["Velocity PI -> Angle"]
        C_BARO["BMP280 (5Hz)"] --> C_SW["Chon 1 trong 2 (LiDAR hoac Baro)"]
        C_MTF --> C_SW
    end

    subgraph YOURS["ESP32_FC (DroneFC_CRSF_DShot_ManualAcc)"]
        direction LR
        Y_MTF["MTF-01 (MicoLink)"] --> Y_MED["Median 3 (Flow) / Median 5 (ToF)"]
        Y_GYRO["FlowGyroHistory (Tre 15ms)"] --> Y_COMP["Bu Gyro + Bu Lever-Arm"]
        Y_MED --> Y_COMP --> Y_LPF["LPF thich nghi theo Quality"] --> Y_POS["Cascaded Pos P -> Vel PI + Slew"]
        Y_ACC["ICM-20602 AccZ (500Hz)"] --> Y_KF["Kalman 3-state (z, vz, bias)"]
        Y_BARO["BMP388 (50Hz)"] --> Y_KF --> Y_CLIMB["Climb PI + LandingDetector"]
    end
```

---

## 5. Tổng kết đánh giá

1. **Hệ thống `ESP32_FC` của bạn vượt trội hoàn toàn** về nền tảng kỹ thuật và độ an toàn bay:
   * Tận dụng FreeRTOS đa nhân 500 Hz với IMU giao tiếp SPI 10 MHz thay vì single-loop 250 Hz qua I2C.
   * Có mô hình vật lý chuẩn cho Optical Flow (bù trễ truyền thông 15 ms, bù vận tốc góc gyro, bù lệch tâm lever-arm, lọc median + LPF thích nghi) và Kalman 3 trạng thái cho độ cao.
   * Cơ chế an toàn đầy đủ: kiểm tra CRC CRSF, Failsafe tự hạ cánh, `LandingDetector` tự tắt máy khi chạm đất, chống windup có điều kiện và chuyển mode không giật (`pid_climb_seed`, `AttitudeTransition`).
2. **Điểm có thể tham khảo từ `ESP32-Flight-Controller-Drone`**:
   * Tool [optical_flow_bmp280_monitor.py](file:///D:/Drone/ESP32-Flight-Controller-Drone/optical_flow_bmp280_monitor.py) giao tiếp qua BLE để vẽ đồ thị live các thông số bay (Height, Flow Quality, Vel Z) — rất hữu ích nếu bạn muốn phát triển thêm công cụ tune PID/Position Hold không dây ngoài sân bay.
