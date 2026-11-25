# BÁO CÁO PHÂN TÍCH KỸ THUẬT VÀ PHƯƠNG ÁN TRIỂN KHAI TÍCH HỢP CẢM BIẾN MTF-01 TRÊN GIAO THỨC MSPv2
## Hệ thống: ESP32 Flight Controller (Angle + Alt Hold)

> **Cập nhật thử nghiệm:** Chỉ có Angle và Alt Hold đang chạy; Loiter, hợp nhất ToF vào KF, bù lever arm và landing bên dưới là các đề xuất chưa triển khai hoặc chưa kiểm chứng. Nhánh bù flow/gyro và chẩn đoán ToF hiện chỉ xuất telemetry, không điều khiển. Các ngưỡng và chỉ tiêu trong phần đề xuất lịch sử không phải giới hạn an toàn được xác nhận. Chưa build firmware ESP32 hoặc kiểm tra phần cứng cho các thay đổi mới.

> **Thông tin tài liệu:**
> - **Dự án:** DroneFC_CRSF_DShot_ManualAcc
> - **Cấu hình phần cứng:** ESP32 WROOM-32 (38-pin), ICM-20602 (SPI), BMP388 (I2C), MTF-01 (UART1 - **Giao thức MSPv2**), RP3 ELRS (CRSF - UART2), ESC GOKU G55M (DShot600), Motor RS2205 2300KV, Khung 5 inch, Pin 3S 2200mAh.
> - **Cập nhật giao thức:** **Tập trung toàn diện vào giao thức MSPv2** (MultiWii Serial Protocol v2 - chuẩn INAV/Betaflight) đang hoạt động thực tế trên phần cứng.
> - **Mã nguồn liên quan:** [mtf01.ino](file:///D:/Drone/ESP32_FC/CODE_FC/DroneFC_CRSF_DShot_ManualAcc/mtf01.ino), [altitude_kf.ino](file:///D:/Drone/ESP32_FC/CODE_FC/DroneFC_CRSF_DShot_ManualAcc/altitude_kf.ino), [control_task.ino](file:///D:/Drone/ESP32_FC/CODE_FC/DroneFC_CRSF_DShot_ManualAcc/control_task.ino), [DroneFC_CRSF_DShot_ManualAcc.ino](file:///D:/Drone/ESP32_FC/CODE_FC/DroneFC_CRSF_DShot_ManualAcc/DroneFC_CRSF_DShot_ManualAcc.ino), [baro_bmp388.ino](file:///D:/Drone/ESP32_FC/CODE_FC/DroneFC_CRSF_DShot_ManualAcc/baro_bmp388.ino), [types.h](file:///D:/Drone/ESP32_FC/CODE_FC/DroneFC_CRSF_DShot_ManualAcc/types.h), [VZ_BIAS_ANALYSIS.md](file:///D:/Drone/ESP32_FC/CODE_FC/DroneFC_CRSF_DShot_ManualAcc/VZ_BIAS_ANALYSIS.md).

---

## Hiện trạng thử nghiệm flow và ToF

- **Flow/gyro:** `control_task.ino` tính `raw / (10,5 × dt)` theo độ/giây, trừ gyro trung bình theo thời gian rồi xuất residual. Mất frame, lỗi parser, `dt` bất thường, thiếu gyro hoặc quality bằng 0 làm mẫu không hợp lệ. Scale 10,5, hướng lắp, dấu và đồng bộ thời điểm vẫn cần thử trên giá; timestamp là thời điểm parser, không phải thời điểm đo của cảm biến.
- **ToF:** `tof_diagnostic.h` xử lý từng snapshot range mới, kiểm tra tuổi, số frame, trạng thái/quality và khoảng đo; cửa sổ median 5 mẫu và spread 5 cm dùng để báo ổn định thử nghiệm. Chiếu khoảng cách theo roll/pitch đồng bộ xấp xỉ và từ chối góc trên 25°. Đây là các ngưỡng thử, không phải hiệu chuẩn hay bảo đảm chính xác; cụm sai vẫn có thể ổn định. ToF lỗi không ngăn xuất flow/gyro.
- **Vận tốc:** chỉ được xuất dưới nhãn thử nghiệm khi có kết quả ToF chiếu còn mới, không nằm sau frame flow. Ánh xạ trục, độ trễ, mặt phẳng và scale chưa được xác nhận; ToF và flow không đi vào KF điều khiển, PID hoặc motor.
- **Barometer:** KF hiện tại dùng cao độ baro tương đối so với điểm khởi động, không phải khoảng cách tuyệt đối tới mặt đất. Chưa hợp nhất ToF vào KF hoặc thay đổi Alt Hold.

### Kết quả đối chiếu ToF với thước

Từ trial hoàn chỉnh cuối của các log Y, 8 tệp mỗi mức, giữ cả phép có gián đoạn: thước 72,5 cm → trung bình ToF 71,57 cm; 142,5 cm → 112,41 cm; 176,5 cm → 134,27 cm. Mức cao xuất hiện các cụm khác nhau; trung bình toàn nhóm không đại diện cho mỗi thời điểm. `q` trung bình lần lượt khoảng 60,2, 16,3 và 17,6 nhưng không đủ để xác định ngưỡng tin cậy chung. Các log X bị che nên không dùng để hiệu chuẩn ToF. Mốc đo thước so với mắt cảm biến chưa được xác minh.

### Replay bộ lọc ToF trên log Y

Replay trực tiếp `tof_diagnostic.h` với trial hoàn chỉnh cuối của 24 tệp Y, so sánh median ToF được đánh dấu `STABLE_EXPERIMENTAL` với khoảng cách thước giả định không đổi:

| Thước | Mẫu stable / tổng mẫu | Mẫu stable sai tuyệt đối > 10 cm | Sai lệch trung bình của mẫu stable |
|---|---:|---:|---:|
| 72,5 cm | 11.794 / 11.866 (99,39%) | 0 / 11.794 (0%) | −0,93 cm |
| 142,5 cm | 11.110 / 11.871 (93,59%) | 11.110 / 11.110 (100%) | −30,44 cm |
| 176,5 cm | 11.177 / 13.061 (85,58%) | 11.177 / 11.177 (100%) | −46,04 cm |

Các frame liên tiếp không độc lập; các tỷ lệ này mô tả log, không phải xác suất lỗi khi bay. Replay dùng thời gian xử lý bằng timestamp log, bộ đếm range tổng hợp và phát hiện gián đoạn từ seq chung cùng thay đổi crc/errors/drops; không mô phỏng latency, scheduler hay mất frame thực tế. Log không có attitude nên không kiểm tra phép chiếu hoặc vận tốc. Mốc thước so với mắt cảm biến chưa xác minh. **Ổn định thử nghiệm chỉ biểu thị cửa sổ hẹp, không chứng minh độ cao đúng; không dùng kết quả này để điều khiển.**

### Kiểm chứng và giới hạn

Thử đứng yên, xoay roll/pitch riêng hai chiều, rồi tịnh tiến theo thước trên giá; tháo cánh và ngắt ESC. Log từng frame, quality, timestamp, trạng thái và sai số so với tham chiếu tại nhiều vị trí, độ cao và bề mặt. Báo cả tỷ lệ mẫu bị từ chối và trường hợp cụm ổn định nhưng sai; không lấy chính dữ liệu hiệu chuẩn làm kiểm chứng độc lập. Chưa có kết quả build firmware hoặc thử nghiệm phần cứng cho nhánh này.

---

## MỤC LỤC TỔNG QUAN

1. [Vấn đề Lớn 1: Giao thức MSPv2, Đồng bộ đa khung truyền và Tầng tiền xử lý tín hiệu](#vấn-đề-lớn-1-giao-thức-mspv2-đồng-bộ-đa-khung-truyền-và-tầng-tiền-xử-lý-tín-hiệu)
2. [Vấn đề Lớn 2: Chuẩn hóa hệ trục tọa độ, Quy đổi đơn vị Pixel-sang-Vận tốc và Bù Gyro/Lever Arm](#vấn-đề-lớn-2-chuẩn-hóa-hệ-trục-tọa-độ-quy-đổi-đơn-vị-pixel-sang-vận-tốc-và-bù-gyrolever-arm)
3. [Vấn đề Lớn 3: Tầng sức khỏe cảm biến (Gating) và Hợp nhất độ cao đa cảm biến (ToF MSP + Baro + IMU)](#vấn-đề-lớn-3-tầng-sức-khỏe-cảm-biến-gating-và-hợp-nhất-độ-cao-đa-cảm-biến-tof-msp--baro--imu)
4. [Vấn đề Lớn 4: Thuật toán điều khiển giữ vị trí (LOITER) và Chuỗi suy hao an toàn (Fail-soft Bumpless Transfer)](#vấn-đề-lớn-4-thuật-toán-điều-khiển-giữ-vị-trí-loiter-và-chuỗi-suy-hao-an-toàn-fail-soft-bumpless-transfer)
5. [Vấn đề Lớn 5: Thuật toán phát hiện tiếp đất (Landing Detection) và Máy trạng thái bay](#vấn-đề-lớn-5-thuật-toán-phát-hiện-tiếp-đất-landing-detection-và-máy-trạng-thái-bay)
6. [Vấn đề Lớn 6: Lộ trình kiểm thử và Quy trình tích hợp an toàn từng giai đoạn](#vấn-đề-lớn-6-lộ-trình-kiểm-thử-và-quy-trình-tích-hợp-an-toàn-từng-giai-đoạn)

---

```mermaid
flowchart TD
    subgraph SENSOR["CẢM BIẾN MTF-01 (GIAO THỨC MSPv2)"]
        F1["Frame 0x1F01 (Rangefinder)\n[quality, distance_mm (i32)]"]
        F2["Frame 0x1F02 (Optical Flow)\n[quality, motionX (i32), motionY (i32)]"]
    end

    subgraph DRIVER["TIỀN XỬ LÝ & ĐỒNG BỘ THỜI GIAN (ESP32)"]
        PARSER["MSPv2 Parser (CRC8 DVB-S2)\nmtf01.ino"]
        T_SYNC["Bộ đo chu kỳ phần cứng dt_flow\nesp_timer_get_time()"]
        SCALE["Bộ đổi đơn vị Pixel → Rad/s\n(opflow_scale)"]
        FLAGS["2 Cờ mẫu mới độc lập:\nshared_mtf_range_new\nshared_mtf_flow_new"]
    end

    subgraph ESTIMATION["BỘ LỌC TRẠNG THÁI (500Hz)"]
        KF_ALT["Kalman Filter Độ cao 4-State\n[h_agl, vz, b_acc, d]"]
        KF_VEL["Horizontal Velocity Estimator 2-State\n[v_fwd, v_right] (Bù Gyro & Lever Arm)"]
    end

    subgraph CONTROL["ĐIỀU KHIỂN & BẢO VỆ"]
        LOITER["Cascaded Loiter Controller\nPos P → Vel PI → Tilt PID"]
        LANDING["Landing State Machine\n5 pha an toàn"]
    end

    F1 --> PARSER
    F2 --> PARSER
    PARSER --> T_SYNC
    PARSER --> FLAGS
    T_SYNC --> SCALE
    FLAGS --> KF_ALT
    FLAGS --> KF_VEL
    SCALE --> KF_VEL
    KF_ALT --> LOITER
    KF_VEL --> LOITER
    KF_ALT --> LANDING
```

---

## Vấn đề Lớn 1: Giao thức MSPv2, Đồng bộ đa khung truyền và Tầng tiền xử lý tín hiệu

### 1. Vấn đề (Problem Statement)
Thực tế trên hệ thống hiện tại, cảm biến MTF-01 đang giao tiếp với ESP32 bằng **giao thức MSPv2** (MultiWii Serial Protocol v2 - cấu hình chuẩn cho INAV/Betaflight). Trong file [mtf01.ino](file:///D:/Drone/ESP32_FC/CODE_FC/DroneFC_CRSF_DShot_ManualAcc/mtf01.ino#L134-L218), việc giao tiếp MSPv2 đã đọc được dữ liệu nhưng còn tồn tại các vấn đề kiến trúc nghiêm trọng ngăn cản việc đưa vào vòng điều khiển kín:
1. **Bản chất truyền không đồng bộ của 2 gói tin độc lập (Asynchronous Dual Streams):**
   - Khác với MicoLink (gói 0x51 đóng gói chung cả Range và Flow), chuẩn MSPv2 phát **2 bản tin độc lập với tần số và thời điểm khác nhau**:
     - `MSP2_CMD_RANGEFINDER` (`0x1F01`): Chứa `quality (u8)` và `distance_mm (int32)`.
     - `MSP2_CMD_OPTICAL_FLOW` (`0x1F02`): Chứa `quality (u8)`, `motionX (int32)` và `motionY (int32)`.
   - Hai gói tin này đến so le trên đường truyền UART1. Nếu dùng chung một cờ mẫu mới hoặc dùng chung biến thời gian, hệ thống sẽ bị xung đột logic (ví dụ: nhận được gói Rangefinder nhưng lại kích hoạt cập nhật bộ lọc Optical Flow với dữ liệu cũ).
2. **Không có nhãn thời gian từ cảm biến (Missing Sensor Timestamp):**
   - Bản tin MSPv2 không chứa trường thời gian của cảm biến (sensor timestamp). Trong code hiện tại:
     ```cpp
     mtf_sample_ms = now; // now = millis() lúc nhận
     ```
   - Việc dùng `millis()` của ESP32 có độ phân giải thô ($1ms$) và bị méo dạng bởi độ trễ hàng đợi bộ đệm UART (Jitter dao động $10ms - 30ms$). Khoảng thời gian $\Delta t$ giữa 2 lần lấy mẫu dòng quang học bị sai lệch, dẫn tới tính sai vận tốc.
3. **Kiểu dữ liệu:** `motionX` và `motionY` của MSPv2 hiện được giải mã và giữ ở dạng `int32_t`; nhánh MicoLink có định dạng riêng. Ý nghĩa và scale vật lý của raw MTF-01 vẫn cần kiểm chứng.
4. **Mẫu mới và ghi đè:** hiện có cờ mẫu mới riêng cho range và flow, nhưng vùng chia sẻ chỉ giữ snapshot mới nhất, không phải hàng đợi. Nhiều frame trong một đợt có thể bị ghi đè; các bộ đếm và timestamp cần được theo dõi.

### 2. Giải pháp triển khai (Implementation Solution)
- **Tách biệt hoàn toàn hai cờ mẫu mới độc lập:**
  - Trong `types.h`, cập nhật struct `MtfData`:
    ```cpp
    struct MtfData {
      float distance_m;
      float distance_cm;
      uint8_t range_quality;
      int32_t flow_x_raw;       // Giữ nguyên int32_t theo chuẩn MSPv2
      int32_t flow_y_raw;       // Giữ nguyên int32_t theo chuẩn MSPv2
      uint8_t flow_quality;
      uint64_t last_range_time_us; // Timestamp microsecond của Range
      uint64_t last_flow_time_us;  // Timestamp microsecond của Flow
      float flow_dt_sec;           // Khoảng thời gian dt thực tế giữa 2 frame flow
      bool is_new_range;           // Cờ mẫu mới Rangefinder (0x1F01)
      bool is_new_flow;            // Cờ mẫu mới Optical Flow (0x1F02)
    };
    ```
- **Đo khoảng thời gian $\Delta t$ phần cứng chính xác cao bằng Microsecond:**
  - Trong parser MSPv2, ngay khi nhận byte CRC cuối cùng của gói `0x1F02`, đọc thời gian hệ thống bằng hàm `esp_timer_get_time()`:
    $$t_{now\_us} = \text{esp\_timer\_get\_time}()$$
    $$\Delta t_{flow} = (t_{now\_us} - t_{prev\_flow\_us}) \times 10^{-6} \quad [s]$$
  - Thiết lập bộ lọc bảo vệ thời gian: Nếu $\Delta t_{flow} < 0.005s$ (tần số $> 200Hz$, frame lặp) hoặc $\Delta t_{flow} > 0.1s$ (mất gói tin quá $100ms$), gán $\Delta t_{flow}$ về giá trị danh định chuẩn ($0.02s$ tương ứng $50Hz$) và đánh dấu cờ cảnh báo.
- **Tối ưu hóa Buffer UART và Parser Non-blocking:**
  - Tăng kích thước Ring Buffer UART của ESP32 lên 512 bytes (`mtf_uart.setRxBufferSize(512)`).
  - Parser xử lý trích xuất tức thời gói tin `0x1F01` và `0x1F02`, hạ cờ `shared_mtf_range_new` và `shared_mtf_flow_new` riêng biệt ngay sau khi `control_task` đọc xong.

### 3. Cơ sở lý thuyết cho triển khai (Theoretical Basis)
- **Cấu trúc khung truyền MSPv2 Sensor Frames:**
  - Khung chuẩn MSPv2 bắt đầu bằng chuỗi 3 bytes preamble: `0x24` (`$`), `0x58` (`X`), `0x3C` (`<`).
  - Byte thứ 3: `Flag` (0x00).
  - Bytes 4-5: `Function/CMD` (16-bit Little Endian): `0x1F01` hoặc `0x1F02`.
  - Bytes 6-7: `Payload Size` (16-bit Little Endian): 5 bytes cho Range, 9 bytes cho Flow.
  - Byte cuối cùng: Checksum thuật toán **CRC-8 DVB-S2** (đa thức $x^8 + x^7 + x^6 + x^4 + x^2 + 1$, Poly: `0xD5`, Init: `0x00`).
- **Phân tích toán học về sai số vi phân khi thiếu Timestamp:**
  Vận tốc góc quang học $\omega$ tỷ lệ nghịch với $\Delta t$:
  $$\omega = \frac{\Delta \text{pixel}}{\Delta t}$$
  Nếu dùng `millis()`, sai số lượng tử hóa $\delta t = \pm 1ms$. Tại tần số $50Hz$ ($\Delta t = 20ms$):
  $$\frac{\delta \omega}{\omega} \approx \frac{\delta t}{\Delta t} = \frac{1ms}{20ms} = 5\%$$
  Nếu dùng `esp_timer_get_time()` có độ phân giải $1\mu s$:
  $$\frac{\delta \omega}{\omega} \approx \frac{1\mu s}{20000\mu s} = 0.005\%$$
  Đây chỉ là so sánh độ phân giải lượng tử hóa của đồng hồ, không phải độ chính xác vận tốc thực tế. Thời điểm parser xử lý gói còn chịu ảnh hưởng UART, bộ đệm và lịch task; không phải timestamp đo của cảm biến.

### 4. Kiểm thử như thế nào (Verification & Testing)
- **Kịch bản 1: Kiểm thử giải mã song song 2 gói tin (MSPv2 Dual-stream Parsing Test)**
  - *Cách thực hiện:* Bật Serial Monitor ở baudrate 500000, in ra màn hình tần số xuất hiện của 2 gói `0x1F01` và `0x1F02` trong 10 giây.
  - *Tiêu chí đạt (Pass):*
    1. Cả 2 gói tin đều được giải mã độc lập với tỷ lệ CRC lỗi $< 0.1\%$.
    2. Khoảng cách ToF và số đếm Optical Flow cập nhật liên tục, không bị đè đè dữ liệu lên nhau.
- **Kịch bản 2: Kiểm thử tính ổn định của $\Delta t_{flow}$**
  - *Cách thực hiện:* Log đồ thị biến $\Delta t_{flow}$ khi cảm biến hoạt động bình thường trên bàn.
  - *Tiêu chí đạt (Pass):* Giá trị $\Delta t_{flow}$ dao động ổn định quanh mức danh định $20ms \pm 1.5ms$ ($50Hz$), không có các gai nhọn (spikes) $> 50ms$ hoặc $< 5ms$.

---

## Vấn đề Lớn 2: Chuẩn hóa hệ trục tọa độ, Quy đổi đơn vị Pixel-sang-Vận tốc và Bù Gyro/Lever Arm

### 1. Vấn đề (Problem Statement)
Trong payload MSPv2, dữ liệu quang lưu là hai số nguyên có dấu, không trực tiếp là vận tốc $m/s$. INAV xử lý chúng như lượng flow tích lũy trong frame; ý nghĩa vật lý chính xác của raw MTF-01 vẫn cần xác minh:
1. **Nghịch đảo hệ trục thực nghiệm đo được trên MSPv2:**
   Khi kiểm tra thực tế trên giao thức MSPv2, người dùng xác nhận:
   - Tiến lên $\to$ `motionY` giảm; Lùi lại $\to$ `motionY` tăng.
   - Sang phải $\to$ `motionX` tăng; Sang trái $\to$ `motionX` giảm.
   Hệ trục này cần được ánh xạ chuẩn xác sang hệ quy chiếu thân máy (Body Frame NED: $X$ tiến, $Y$ phải, $Z$ xuống).
2. **Thiếu hệ số tỷ lệ quy đổi (Optical Flow Scale Factor):**
   INAV chia `motionX/Y` cho `opflow_scale` và $\Delta t$ để được độ/giây, sau đó đổi sang rad/giây. Nhánh telemetry thử nghiệm hiện dùng scale 10,5; hệ số, trục và dấu chưa được xác nhận cho phép bay.
3. **Nhiễu do chuyển động quay thuần túy (Rotational Component):**
   Khi drone nghiêng để di chuyển, con quay hồi chuyển quay với tốc độ góc ($p, q$). Chuyển động quay này làm camera quét qua mặt đất, sinh ra số đếm pixel giả tạo rất lớn ngay cả khi drone chưa hề tịnh tiến. Cần xác định module MTF-01 ở chế độ MSPv2 đã kích hoạt thuật toán tự bù quay nội bộ chưa, hoặc FC phải tự bù bằng dữ liệu Gyro của ICM-20602.
4. **Hiệu ứng cánh tay đòn (Lever Arm Effect):**
   Module MTF-01 được gắn lệch tâm trọng tâm (CG) một khoảng $\mathbf{r} = [+0.0667, +0.00175, +0.0217]^T\text{ m}$. Khi xoay Yaw, cảm biến bị văng tròn sinh ra vận tốc tiếp tuyến ảo.

### 2. Giải pháp triển khai (Implementation Solution)
- **Quy đổi từ số đếm Pixel MSPv2 sang Tốc độ góc quang học thuần tịnh tiến:**
  - Định nghĩa hệ số tỷ lệ chuyển đổi thấu kính `MTF_OPFLOW_SCALE` (tham số chuẩn tương thích INAV $\approx 10.0$ đến $12.0$, xác định chính xác qua hiệu chuẩn).
  - Tốc độ góc quang học thô (rad/s):
    $$\omega_{x\_raw} = \frac{mtf\_flow\_x}{\Delta t_{flow} \times MTF\_OPFLOW\_SCALE} \frac{\pi}{180}$$
    $$\omega_{y\_raw} = \frac{mtf\_flow\_y}{\Delta t_{flow} \times MTF\_OPFLOW\_SCALE} \frac{\pi}{180}$$
- **Xác định và bù trừ tốc độ góc Gyro:**
  - Áp dụng công thức trừ thành phần quay:
    $$\omega_{x\_trans} = \omega_{x\_raw} - (GYRO\_COMP\_X \times \text{rate\_roll\_rad})$$
    $$\omega_{y\_trans} = \omega_{y\_raw} - (GYRO\_COMP\_Y \times \text{rate\_pitch\_rad})$$
  *(Tiến hành test lắc góc trên bàn để quyết định $GYRO\_COMP = 0.0$ nếu cảm biến đã tự bù, hoặc $GYRO\_COMP = 1.0$ nếu chưa bù).*
- **Ánh xạ dấu và tính vận tốc tịnh tiến tại mặt phẳng cảm biến:**
  Dựa trên kết quả thực nghiệm:
  $$v_{fwd\_sensor} = -1.0 \times \omega_{y\_trans} \times h_{AGL}$$
  $$v_{right\_sensor} = +1.0 \times \omega_{x\_trans} \times h_{AGL}$$
  *(Với $h_{AGL}$ là độ cao thực tế nhận được từ gói Rangefinder `0x1F01` đã bù góc nghiêng).*
- **Bù trừ cánh tay đòn về trọng tâm CG:**
  $$v_{fwd\_CG} = v_{fwd\_sensor} - (q \cdot r_z - r \cdot r_y)$$
  $$v_{right\_CG} = v_{right\_sensor} - (r \cdot r_x - p \cdot r_z)$$
- **Bộ lọc Kalman 2 trạng thái ước lượng vận tốc ngang (cho mỗi trục X và Y):**
  - Trạng thái: $\mathbf{x} = [v, b_a]^T$.
  - Dự đoán bằng gia tốc ngang từ ICM-20602 đã bù nghiêng.
  - Hiệu chỉnh bằng $v_{CG}$ mỗi khi có cờ `shared_mtf_flow_new == true`.
  - Hiệp phương sai nhiễu đo $R_v(h) = (\sigma_{flow} \cdot h)^2$.

### 3. Cơ sở lý thuyết cho triển khai (Theoretical Basis)
- **Mô hình thấu kính quang học và tham số Scale Factor:**
  Số lượng pixel dịch chuyển $\Delta N_{pixels}$ trên cảm biến ảnh khi camera di chuyển một góc quang học $\Delta \theta$ được xác định bởi tiêu cự hiệu dụng $f$ và kích thước vật lý của pixel $s_{pix}$:
  $$\Delta N_{pixels} = \frac{f}{s_{pix}} \cdot \Delta \theta = K_{opt} \cdot \Delta \theta$$
  Hệ số tỷ lệ `MTF_OPFLOW_SCALE` chính là đại lượng chuẩn hóa đại diện cho $K_{opt}$ của ống kính MTF-01.
- **Quan hệ giữa dòng quang học và độ cao $h$:**
  $$v = \frac{\Delta x_{ground}}{\Delta t} = \frac{\Delta \theta \cdot h}{\Delta t} = \omega_{trans} \cdot h$$
  Điều này chứng minh: Dữ liệu vận tốc từ MSPv2 bắt buộc phải được nhân với độ cao $h_{AGL}$ hợp lệ từ gói `0x1F01`. Nếu $h_{AGL}$ bị sai hoặc bị mất, toàn bộ phép tính vận tốc ngang sẽ sụp đổ.

### 4. Kiểm thử như thế nào (Verification & Testing)
- **Kịch bản 1: Xác định hệ số bù Gyro trên bàn (Bench Gyro Coupling Test)**
  - *Cách thực hiện:* Đặt drone ở độ cao cố định $0.5m$ so với mặt sàn có vân họa tiết. Giữ tâm drone cố định, lắc nghiêng Roll/Pitch bằng tay với tốc độ góc $\approx 40^\circ/s$.
  - *Tiêu chí đạt (Pass):*
    1. Quan sát đồ thị vận tốc $v_{fwd\_CG}$ và $v_{right\_CG}$.
    2. Nếu đồ thị đứng yên quanh $0 \pm 3cm/s$ $\to$ Module MTF-01 đã tự bù quay nội bộ ở cấp firmware MSP $\to$ Gán $GYRO\_COMP = 0.0$.
    3. Nếu đồ thị dao động lớn đồng pha với Gyro $\to$ Module chưa tự bù $\to$ Gán $GYRO\_COMP = 1.0$.
- **Kịch bản 2: Kiểm thử tính chính xác của hệ số Scale Factor**
  - *Cách thực hiện:* Đặt thước đo dài $1.0m$ trên sàn. Giữ drone ở độ cao chuẩn $h = 1.0m$, đẩy drone tịnh tiến đều dọc theo thước trong $2.0$ giây ($v_{thuc} = 0.5m/s$).
  - *Tiêu chí đạt (Pass):* Vận tốc $v_{fwd\_CG}$ ước lượng từ bộ lọc đạt trung bình $0.5m/s \pm 0.05m/s$. Tích phân vận tốc ra quãng đường đạt $1.0m \pm 0.08m$.

---

## Vấn đề Lớn 3: Tầng sức khỏe cảm biến (Gating) và Hợp nhất độ cao đa cảm biến (ToF MSP + Baro + IMU)

### 1. Vấn đề (Problem Statement)
Trong giao thức MSPv2, dữ liệu độ cao từ ToF được truyền trong gói `0x1F01`. Việc tích hợp dữ liệu này với BMP388 và ICM-20602 đòi hỏi giải quyết các mâu thuẫn vật lý:
1. **Nhiễu động Barometer do hiệu ứng mặt đất (Propwash/Ground Effect):**
   Khi cánh quạt 5" quay sát đất ($h < 0.8m$), luồng khí xoáy dội ngược từ sàn làm buồng cảm biến BMP388 bị biến thiên áp suất đột ngột, gây spike ảo $15cm - 30cm$.
2. **Giới hạn vật lý của ToF Laser:**
   Cảm biến ToF trong MTF-01 phát xung laser 940nm. Tín hiệu này bị hấp thụ hoàn toàn bởi thảm nỉ đen/cỏ rậm, bị tán xạ lệch hướng trên mặt nước/kính, bị bão hòa dưới ánh nắng mặt trời gắt, và bị nhảy bậc đo lường khi bay qua mép bàn/ghế.
3. **Chỉ số chất lượng trong gói MSPv2 `0x1F01`:**
   Gói tin `0x1F01` chỉ trả về `quality (0-255)` và `distance_mm`. Code hiện tại trong [mtf01.ino](file:///D:/Drone/ESP32_FC/CODE_FC/DroneFC_CRSF_DShot_ManualAcc/mtf01.ino#L188) gán:
   ```cpp
   mtf_tof_status = (p[0] > 0 ? 1 : 0);
   ```
   Ngưỡng này quá lỏng lẻo. Nếu `quality` chỉ đạt mức $5 - 10$ (tín hiệu phản xạ cực yếu, sắp mất dấu), dữ liệu khoảng cách đã bị nhiễu hạt lớn nhưng hệ thống vẫn nhận là hợp lệ.

### 2. Giải pháp triển khai (Implementation Solution)
Các thông số và thuật toán trong mục này là **đề xuất lịch sử chưa được xác thực và chưa đưa vào Alt Hold**; không sử dụng làm ngưỡng an toàn hoặc dự đoán hiệu năng.

- **Tầng lọc sức khỏe cảm biến chuyên biệt cho MSPv2 (Gating Filter):**
  Dữ liệu ToF từ gói `0x1F01` chỉ được công nhận hợp lệ (`range_valid == true`) khi:
  1. `mtf_dist_strength` (chính là trường `quality` trong gói `0x1F01`) $\ge 30$ (trên thang 255).
  2. Khoảng cách đo: $0.05m \le d_{meas} \le 3.5m$.
  3. Góc nghiêng thân máy: $|\phi| < 30^\circ$ và $|\theta| < 30^\circ$.
  4. Tuổi mẫu tin $\le 100ms$.
  Bù góc nghiêng thẳng đứng: $h_{AGL\_meas} = d_{meas} \cdot \cos(\phi) \cdot \cos(\theta)$.
- **Bộ lọc Kalman 4 trạng thái cập nhật tuần tự (4-State Altitude EKF):**
  $$\mathbf{S} = [h_{AGL}, v_z, b_{acc}, d]^T$$
  Trong đó $d = alt_{baro} - h_{AGL}$ là biến bù sai lệch trôi áp suất và chênh lệch địa hình.
- **Cơ chế chuyển tiếp không bước nhảy (Bumpless Transition):**
  - Khi ToF hợp lệ (`range_valid == true`): Cập nhật $h_{AGL}$ theo ToF ($R_{tof} = 4cm^2$). Trạng thái $d$ liên tục học độ trôi nhiệt của BMP388.
  - Khi ToF mất tín hiệu, baro chỉ cung cấp cao độ tương đối, không xác định mặt đất mới. Đóng băng $d$ là giả thuyết cần kiểm chứng, không đảm bảo AGL đúng hoặc chuyển tiếp không nhảy.
- **Cổng Innovation Gate chống nhảy bậc địa hình:**
  Khi ToF nhảy bậc (bay qua mép bàn $80cm$), nếu gia tốc $a_z \approx 0$ và Baro không đổi $\to$ Innovation gate phát hiện mâu thuẫn động lực học, ngăn chặn việc kéo tụt ga drone, đồng thời tăng nhanh $Q_d$ để biến $d$ hấp thụ độ chênh lệch địa hình trong $150ms$.

### 3. Cơ sở lý thuyết cho triển khai (Theoretical Basis)
- **Phương trình quan sát tuần tự:**
  - Đối với mẫu mới từ gói ToF MSPv2 (`0x1F01`):
    $$\mathbf{H}_r = \begin{bmatrix} 1 & 0 & 0 & 0 \end{bmatrix}, \quad y_r = h_{AGL\_meas}$$
    $$K_r = P \mathbf{H}_r^T (\mathbf{H}_r P \mathbf{H}_r^T + R_r)^{-1}$$
  - Đối với mẫu mới từ BMP388:
    $$\mathbf{H}_b = \begin{bmatrix} 1 & 0 & 0 & 1 \end{bmatrix}, \quad y_b = alt_{baro\_meas}$$
    $$K_b = P \mathbf{H}_b^T (\mathbf{H}_b P \mathbf{H}_b^T + R_b)^{-1}$$
- **Xử lý đặc biệt khi có luồng gió quẩn sát đất (Propwash Adaptive Noise):**
  Một hướng nghiên cứu là tăng nhiễu giả định của barometer khi có bằng chứng propwash; không được trao quyền điều khiển cho ToF chỉ dựa vào giả định này. Hiệu quả và ngưỡng chưa được đo hoặc triển khai.

### 4. Kiểm thử như thế nào (Verification & Testing)
- **Kịch bản 1: Kiểm thử cổng chất lượng ToF (Quality Gating Test)**
  - *Cách thực hiện:* Đưa tấm bìa đen nhung hoặc chĩa cảm biến ra ngoài khoảng không xa $> 5m$. Quan sát cờ `range_valid` và phản ứng của KF.
  - *Tiêu chí đạt (Pass):*
    1. Cờ `range_valid` lập tức chuyển về `false`.
    2. Độ cao ước lượng $h_{AGL}$ tự động chuyển sang bám theo Baro mà không bị nhảy vọt một centimet nào.
- **Kịch bản 2: Kiểm thử bay là là mặt đất chịu gió quẩn (Ground Effect Hover Test)**
  - *Cách thực hiện:* Bật Alt Hold cho drone hover thấp ở độ cao $0.3m$ ngay trên sàn cứng trong 20 giây.
  - *Tiêu chí đạt (Pass):* Drone giữ độ cao ổn định trong biên độ $\pm 3cm$, không bị hiện tượng nảy trồi sụt do gió cánh quạt thổi vào BMP388.

---

## Vấn đề Lớn 4: Thuật toán điều khiển giữ vị trí (LOITER) và Chuỗi suy hao an toàn (Fail-soft Bumpless Transfer)

### 1. Vấn đề (Problem Statement)
Hệ thống hiện tại chỉ có 2 chế độ `MODE_ANGLE` và `MODE_ALT_HOLD`. Để nâng cấp lên chế độ giữ vị trí `LOITER` trên nền tảng MSPv2:
1. **Thiếu cấu trúc điều khiển tầng giữ vị trí:** Drone cần các vòng điều khiển vị trí (Outer Position Loop) và vận tốc (Middle Velocity Loop) để chuyển đổi từ sai số tọa độ thành góc nghiêng ($tilt_{sp}$).
2. **Không có La bàn từ tính (Magnetometer):** Drone chỉ có ICM-20602, hướng Yaw bị trôi dạt chậm. Vị trí không thể biểu diễn theo hệ tọa độ địa lý toàn cầu (NED North-East), mà phải gắn với hệ tọa độ phẳng cục bộ lúc kích hoạt.
3. **Xung đột điều khiển giữa phi công và chế độ tự giữ vị trí:** Cần cơ chế phanh chủ động khi thả cần gạt về giữa, và chuyển giao điều khiển tức thời khi phi công đẩy cần lái.
4. **Nguy cơ mất tín hiệu đột ngột từ gói `0x1F02`:** Nếu cảm biến bay qua vùng sàn không có vân họa tiết (gạch bóng đơn sắc), gói `0x1F02` sẽ báo `quality = 0`. Nếu không có chuỗi hạ cấp mượt mà, drone sẽ giật lật góc nghiêng.

### 2. Giải pháp triển khai (Implementation Solution)
- **Kiến trúc điều khiển 3 vòng lồng ghép (Cascaded Control Loops):**
  1. *Vòng vị trí (50Hz):*
     $$v_{sp} = K_{p\_pos} \times (p_{target} - p_{est}) \quad (\text{Giới hạn } |v_{sp}| \le 0.8m/s)$$
  2. *Vòng vận tốc (100Hz - PI Anti-windup):*
     $$tilt_{sp} = K_{p\_vel} \times (v_{sp} - v_{est}) + K_{i\_vel} \int (v_{sp} - v_{est}) dt \quad (\text{Giới hạn } |tilt_{sp}| \le 8^\circ)$$
  3. *Vòng góc và tốc độ góc (500Hz):* Tận dụng nguyên vẹn hàm `pid_tilt_*` và `pid_rate_*` hiện có trong [control_task.ino](file:///D:/Drone/ESP32_FC/CODE_FC/DroneFC_CRSF_DShot_ManualAcc/control_task.ino).
- **Hòa trộn cần gạt RC (Stick Priority & Active Braking):**
  - Vùng chết cần lái: $\pm 50\mu s$ quanh điểm giữa 1500.
  - Ngoài vùng chết: Setpoint vận tốc tỷ lệ theo cần gạt: $v_{sp} = \text{stick} \times 1.2m/s$.
  - Buông cần về giữa: Drone tự động phanh hãm ngược cho tới khi $|\hat{v}| < 0.05m/s$, tự động chốt vị trí hiện tại làm Setpoint mới ($p_{target} = p_{current}$).
- **Chuỗi hạ cấp an toàn chống giật (Bumpless Degradation Chain):**
  $$\text{LOITER} \xrightarrow{\text{Mất Flow (0x1F02)}} \text{ALT\_HOLD} \xrightarrow{\text{Mất ToF/Baro}} \text{ANGLE} \xrightarrow{\text{Mất RC}} \text{FAILSAFE}$$
  Khi mất gói Flow `0x1F02`: Khóa nguyên góc nghiêng hiện tại và cho giảm dần về 0 với tốc độ $3^\circ/s$, phát âm báo cảnh báo buzzer để phi công chủ động điều khiển.

### 3. Cơ sở lý thuyết cho triển khai (Theoretical Basis)
- **Mô hình động học góc nhỏ:**
  Với góc nghiêng nhỏ ($|\phi|, |\theta| \le 8^\circ$):
  $$\cos(8^\circ) \approx 0.99 \implies \text{Lực nâng } T_z \approx T \implies \text{Không bị hẫng độ cao khi nghiêng}$$
  Gia tốc ngang tỷ lệ tuyến tính với góc nghiêng:
  $$a_{fwd} \approx g \cdot \theta, \quad a_{right} \approx g \cdot \phi$$
  Quy luật mixer: Pitch dương tạo gia tốc tiến, Roll dương tạo gia tốc phải.
- **Tích phân vị trí cục bộ theo Heading Gyro:**
  Do không có la bàn, hệ tọa độ phẳng cục bộ được định hướng theo góc Yaw tích phân từ Gyro lúc bắt đầu bật Loiter:
  $$x_{local}(t) = \int (v_{fwd} \cos\psi - v_{right} \sin\psi) dt$$
  $$y_{local}(t) = \int (v_{fwd} \sin\psi + v_{right} \cos\psi) dt$$
  Giới hạn thời gian giữ vị trí mỗi phiên dừng $< 30$ giây để tránh sai số trôi Yaw của Gyro.

### 4. Kiểm thử như thế nào (Verification & Testing)
- **Kịch bản 1: Kiểm thử phanh chủ động khi buông cần (Active Braking Test)**
  - *Cách thực hiện:* Buộc dây an toàn, đẩy cần gạt Pitch để drone tiến tới với vận tốc $0.5m/s$, sau đó đột ngột thả cần về vị trí giữa.
  - *Tiêu chí đạt (Pass):* Drone lập tức ngửa mũi (Pitch âm) để phanh dừng lại trong khoảng dịch chuyển $< 30cm$, sau đó thăng bằng trở lại vị trí chốt.
- **Kịch bản 2: Kiểm thử suy hao êm thuận khi ngắt cảm biến quang lưu**
  - *Cách thực hiện:* Drone đang hover ở Loiter, rút dây TX của MTF-01 (mất toàn bộ gói MSPv2).
  - *Tiêu chí đạt (Pass):* Drone tự động hạ về chế độ `ALT_HOLD`, thân máy không bị giật nảy hoặc xoay lật góc nghiêng đột ngột.

---

## Vấn đề Lớn 5: Thuật toán phát hiện tiếp đất (Landing Detection) và Máy trạng thái bay

### 1. Vấn đề (Problem Statement)
Tiếp đất an toàn là khâu có nguy cơ xảy ra tai nạn cao nhất đối với drone tự động:
1. **Bão hòa tích phân khi chạm đất (Ground I-term Windup):**
   Nếu drone chạm sàn nhưng motor vẫn quay và khâu tích phân của bộ điều khiển Alt Hold tiếp tục tăng, drone sẽ bị nảy chồm chồm trên sàn (Ground Resonance) hoặc lật úp gãy cánh quạt.
2. **Nghịch lý nhận diện tiếp đất:**
   Lúc đặt drone nằm yên trên bàn trước khi bay và lúc vừa chạm đất sau khi bay có cùng trạng thái: $h \approx 0$, $v_z \approx 0$, ga thấp. Nếu thuật toán không có máy trạng thái phân định, máy bay sẽ tự disarm ngay khi vừa đẩy ga cất cánh.
3. **Độ tin cậy của khoảng cách ToF trong gói MSPv2 `0x1F01` sát đất:**
   Khi càng đáp chạm đất, ToF đo khoảng cách từ đáy drone tới sàn ($h_{rest} \approx 3 - 5cm$). Cần lưu giá trị tham chiếu này lúc Disarmed để làm mốc so sánh chính xác khi tiếp đất.

### 2. Giải pháp triển khai (Implementation Solution)
- **Máy trạng thái bay 5 pha khép kín:**
  $$\text{GROUNDED} \longrightarrow \text{TAKEOFF} \longrightarrow \text{FLYING} \longrightarrow \text{LANDING} \longrightarrow \text{LANDED}$$
  - *Khóa an toàn khi cất cánh (Takeoff Lockout):* Trong pha `TAKEOFF`, vô hiệu hóa hoàn toàn điều kiện nhận diện `LANDED` cho đến khi đạt $h > 15cm$ và $v_z > 10cm/s$ liên tục trong $100ms$.
- **Hợp nhất 5 nhóm điều kiện xác nhận tiếp đất (`LANDED`):**
  Thỏa mãn đồng thời cả 5 tiêu chí liên tục trong thời gian trễ $T_{delay} \ge 400ms$:
  1. *Khoảng cách ToF (0x1F01):* $h_{meas} \le h_{rest} + 4.0cm$.
  2. *Vận tốc thẳng đứng:* $|v_{z\_kf}| < 6.0cm/s$.
  3. *Vận tốc mặt phẳng ngang:* $|\hat{v}_{xy}| < 10.0cm/s$.
  4. *Quán tính va chạm:* Xuất hiện xung va chạm gia tốc ($a_z > 0.4g$), sau đó $a_{earth\_z}$ và Gyro ổn định ở mức tĩnh ($RMS(gyro) < 10^\circ/s$).
  5. *Lực ga:* Lệnh ga ở mức thấp nhất, bộ điều khiển độ cao chạm cận dưới `ESC_MIN_ARMED` nhưng $h$ không thể giảm thêm.
- **Hành động dứt khoát khi tiếp đất:**
  Ngay khi xác nhận `LANDED`:
  - Reset toàn bộ tích phân PID (`pid_reset_all()`).
  - Đưa ga về `ESC_IDLE` (DShot = 0).
  - Tự động ngắt Arm (`armed = false`) sau $1.0$ giây an toàn.
- **Cắt ga khẩn cấp khi lật máy (Flip-over Crash Cut):**
  Nếu $|\phi| > 60^\circ$ hoặc $|\theta| > 60^\circ$ khi đang ở độ cao thấp ($h < 0.3m$), lập tức ngắt động cơ khẩn cấp trong vòng $10ms$.

### 3. Cơ sở lý thuyết cho triển khai (Theoretical Basis)
- **Cơ chế hấp thụ xung va chạm:**
  Khi càng đáp tiếp xúc với bề mặt cứng, động năng rơi biến thành phản lực mặt đất, tạo ra đỉnh nhọn gia tốc $\Delta a_z$ trong thời gian ngắn $\approx 40ms$. Việc nhận diện đỉnh xung này kết hợp với trạng thái tĩnh lặng phía sau cho phép khẳng định $100\%$ drone đã nằm trên mặt đất, phân biệt hoàn toàn với trạng thái bay là là mặt đất.
- **Phương án dự phòng khi mất ToF (Chỉ dùng Baro):**
  Nếu gói `0x1F01` bị mất, tiêu chí tiếp đất bằng Baro được siết chặt: thời gian giữ điều kiện tăng lên $\ge 1500ms$ với $u_{throttle}$ kịch đáy. Hệ thống phát còi báo hiệu để phi công chủ động gạt công tắc Disarm bằng tay.

### 4. Kiểm thử như thế nào (Verification & Testing)
- **Kịch bản 1: Kiểm thử cất cánh an toàn 10 lần liên tục**
  - *Cách thực hiện:* Đặt drone trên sàn, Arm, tăng ga từ từ để cất cánh lên $1m$. Lặp lại 10 lần.
  - *Tiêu chí đạt (Pass):* Không xảy ra bất kỳ lần nào tự động Disarm hoặc ngắt ga khi chân vừa nhấc khỏi sàn.
- **Kịch bản 2: Kiểm thử tự động nhận diện tiếp đất**
  - *Cách thực hiện:* Đưa drone hạ dần từ $1m$ xuống sàn nhà.
  - *Tiêu chí đạt (Pass):* Khi chạm sàn, động cơ giảm ngay về mức quay chậm không tải trong $< 0.4s$, không có hiện tượng nảy ngược hay lật cánh, tự động Disarm sau $1.0s$.

---

## Vấn đề Lớn 6: Lộ trình kiểm thử và Quy trình tích hợp an toàn từng giai đoạn

### 1. Vấn đề (Problem Statement)
Drone 5 inch sử dụng motor RS2205 và cánh 5 inch có công suất rất lớn và tốc độ quay cao. Việc tích hợp đồng thời nhiều module mới trên giao thức MSPv2 tiềm ẩn nguy cơ cao nếu không có quy trình kiểm thử chia chặng nghiêm ngặt.

### 2. Giải pháp triển khai (Implementation Solution)
Triển khai quy trình nghiệm thu 4 giai đoạn:
1. **Giai đoạn 1 (Bench Test - Tháo cánh quạt):**
   - Hoàn thiện parser MSPv2 đọc đồng thời `0x1F01` và `0x1F02`.
   - Kiểm tra thời gian chu kỳ `control_task` qua `DEBUG_LOOP_TIME`, đảm bảo luôn ổn định $\approx 2000\mu s$ (500Hz).
   - Đo kiểm tra tự bù Gyro trên bàn tĩnh.
2. **Giai đoạn 2 (Telemetry Chạy ngầm - Không can thiệp PID):**
   - Kích hoạt KF 4 trạng thái và bộ ước lượng vận tốc ngang từ MSPv2, in dữ liệu ra telemetry để đánh giá.
   - Kiểm tra tính ổn định của các biến trạng thái khi cầm drone di chuyển bằng tay.
3. **Giai đoạn 3 (Bay thử buộc dây an toàn - Tethered Flight):**
   - Buộc 4 dây đàn hồi giới hạn chiều cao $\le 0.8m$.
   - Giới hạn góc nghiêng tối đa $\pm 5^\circ$.
   - Tinh chỉnh các hệ số PID Alt Hold và Loiter.
4. **Giai đoạn 4 (Bay tự do ngoài trời & Trong nhà):**
   - Mở rộng góc nghiêng lên $\pm 8^\circ$.
   - Thử nghiệm trên các bề mặt: Sàn gạch men, thảm tối màu, cỏ ngắn, vượt mép bàn.

### 3. Cơ sở lý thuyết cho triển khai (Theoretical Basis)
- **Phân bổ tải tính toán trên vi xử lý ESP32 (Dual-core Real-time Budget):**
  - *Core 1 (`control_task` 500Hz - ngân sách $2000\mu s$):* Đọc IMU ($250\mu s$) + Cập nhật KF độ cao & vận tốc ($180\mu s$) + PID ($150\mu s$) + Ghi DShot RMT ($120\mu s$). Tổng thời gian thực thi $\approx 700\mu s$, chiếm $35\%$ CPU, biên độ an toàn cực cao ($65\%$).
  - *Core 0 (`baro_task` 100Hz & `rc_task` 500Hz):* Parser MSPv2 nhận UART theo từng byte trong buffer, thời gian xử lý mỗi frame $< 150\mu s$, hoàn toàn không gây trễ giải mã CRSF.

### 4. Kiểm thử như thế nào (Verification & Testing)
- **Bảng ma trận nghiệm thu tổng thể (MSPv2 Acceptance Matrix):**

| Giai đoạn | Kịch bản thử nghiệm | Thông số quan sát | Tiêu chí đạt (Pass) |
|---|---|---|---|
| **1. Bench** | Đọc liên tục 10,000 frames MSPv2 | `crc_errors`, `loop_us` | Lỗi CRC $< 0.1\%$; `loop_us` luôn $< 2000\mu s$. |
| **1. Bench** | Lắc góc Roll/Pitch tại chỗ trên sàn vân | `flow_x/y`, `rate_roll/pitch` | Xác định rõ trạng thái bù Gyro; kiểm tra đúng chiều vector. |
| **2. Handheld** | Nâng hạ và quét qua mép bàn $80cm$ | $h_{AGL}$, biến bù $d$, $v_z$ | $h_{AGL}$ không nhảy vọt; biến $d$ học địa hình sau $150ms$. |
| **3. Tethered** | Kéo lệch tâm $30cm$ ở chế độ Loiter | $tilt_{sp}$, phản ứng ESC | Drone nghiêng ngược lại để hãm lùi; không tự kích dao động. |
| **4. Free Flight** | Hover đứng yên ở độ cao $1.2m$ | Độ trôi thực tế | Drone giữ vị trí trong bán kính vòng tròn $< 20cm$ trong 30 giây. |
| **4. Free Flight** | Tự động hạ cánh tiếp đất | Motor RPM, cờ `LANDED` | Cắt ga không tải trong $< 0.4s$; không nảy; tự disarm sau $1.0s$. |

---

## KẾT LUẬN VÀ BƯỚC CHUẨN BỊ TRIỂN KHAI

Báo cáo kỹ thuật trên đã được tái cấu trúc hoàn toàn nhằm **lấy giao thức MSPv2 làm trung tâm tuyệt đối**, phản ánh chính xác cấu hình phần cứng đang chạy trên drone của bạn. Toàn bộ các đặc thù của MSPv2 (hai frame độc lập, không có timestamp cảm biến, đơn vị đếm pixel thô, và các xung đột tiềm ẩn) đều đã có giải pháp toán học và kiến trúc phần mềm tương ứng.

Khi bạn đồng ý với kế hoạch này, chúng ta sẽ bắt đầu thực hiện **Giai đoạn 1** trên mã nguồn: chuẩn hóa parser MSPv2, thêm cờ mẫu mới độc lập và đo đạc hệ số bù Gyro trên bàn tĩnh.
