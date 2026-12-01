# Bảng tổng hợp các biến quan trọng trong `DroneFC_CRSF_DShot_ManualAcc`

Tài liệu này liệt kê các biến/trường dữ liệu chính liên quan đến **MTF-01 (ToF + Optical Flow)**, **IMU + Flow Estimator (500 Hz)**, **Position Hold**, **Landing Detector**, **Altitude KF** và **Vòng điều khiển chính** — giúp tra cứu nhanh kiểu dữ liệu, ý nghĩa, nguồn gốc cập nhật và vai trò trong điều khiển bay.

---

## 1. Dữ liệu thô MTF-01 (`mtf_local` — kiểu `MtfData` trong `types.h`)
*Nguồn cập nhật:* `baro_task` (100 Hz) gọi `mtf_publish_sample()` $\rightarrow$ `mtf_update()` (parse gói MicoLink `0x51` qua UART1) $\rightarrow$ ghi vào `shared_mtf`, sau đó `control_task` (500 Hz) lấy về qua `mtf_fetch_shared()`.

| Biến / Trường | Kiểu & Đơn vị | Ý nghĩa | Tham gia điều khiển? |
| :--- | :--- | :--- | :--- |
| `distance_m`, `distance_cm` | `float` ($\text{m}$, $\text{cm}$) | Khoảng cách ToF thô đo từ mắt cảm biến xuống bề mặt. | **Gián tiếp**: qua `tof_diagnostic` (để tính `projected_m`, `flow_height_allowed`, `landed`) và fallback chiều cao `h` trong `flow_comp_process()`. |
| `range_quality` (`strength`) | `uint8_t` ($0 \dots 255$) | Cường độ tín hiệu phản xạ ToF. | **Gián tiếp**: dùng trong `tof_diagnostic` để đánh giá độ tin cậy mẫu ToF. |
| `tof_status` | `uint8_t` ($0$ hoặc $1$) | Cờ trạng thái ToF từ module MTF-01. | **Có (điều kiện chặn)**: `tof_status == 0` bật bit lỗi `2` trong `flow_shadow_reasons`, chặn Position Hold. |
| `flow_x_raw`, `flow_y_raw` | `int16_t` ($\text{cm/s @ 1m}$) | Vận tốc quang lưu thô theo hệ tọa độ mắt cảm biến. | **Gián tiếp**: đầu vào cho `flow_comp_process()` (qua lọc median 3 mẫu, trừ bias, đổi sang $\text{m/s}$). |
| `flow_quality` | `uint8_t` ($0 \dots 255$) | Chất lượng bám ảnh Optical Flow. | **Có**: `< 20` bật bit lỗi `1` (chặn Position Hold); `< 100` làm tăng độ lọc LPF trong `position_hold_shadow`. |
| `flow_status` | `uint8_t` ($0$ hoặc $1$) | Cờ trạng thái Optical Flow từ MTF-01. | **Có (điều kiện chặn)**: `== 0` bật bit lỗi `1`, chặn Position Hold. |
| `last_range_time_us`, `last_flow_time_us` | `uint64_t` ($\mu\text{s}$) | Timestamp (`esp_timer_get_time`) lúc nhận mẫu ToF / Flow. | **Có**: dùng để đồng bộ lịch sử góc nghiêng (`tof_attitude_history`), lịch sử gyro (`flow_gyro_history`) và kiểm tra quá hạn (`200 ms`). |
| `flow_dt_sec`, `flow_dt_warning` | `float` ($\text{s}$), `bool` | Khoảng thời gian giữa 2 frame Flow và cờ cảnh báo nếu `dt` ngoài $[0.005, 0.1]\text{ s}$. | **Có**: `flow_dt_warning` bật bit lỗi `16`, chặn Position Hold. |
| `is_new_range`, `is_new_flow` | `bool` | Cờ báo có mẫu ToF / Flow mới trong chu kỳ `control_task` hiện tại. | **Có**: kích hoạt `tof_diagnostic_update()` và `flow_comp_update()`. |
| `mtf_healthy` | `bool` | `mtf_local.distance_valid` và tuổi mẫu $\le 200\text{ ms}$ (tính trong `mtf_fetch_shared()`). | **Telemetry**: chỉ dùng cho snapshot/log (`tlm_mtf_valid`). |

---

## 2. Chẩn đoán ToF (`tof_diagnostic.result()` — kiểu `TofDiagnosticResult` trong `tof_diagnostic.h`)
*Nguồn cập nhật:* `control_task` gọi `tof_diagnostic_update(gyro_time_us)`.

| Biến / Trường | Kiểu & Đơn vị | Ý nghĩa | Tham gia điều khiển? |
| :--- | :--- | :--- | :--- |
| `status` | `uint8_t` (`TofDiagnosticStatus`) | Trạng thái ổn định ToF (`TOF_WAIT`, `TOF_CANDIDATE`, `TOF_STABLE_EXPERIMENTAL`, `TOF_GAP`, `TOF_INVALID`, `TOF_JUMP`, `TOF_STALE`). | **Có**: phải là `TOF_STABLE_EXPERIMENTAL` mới cho phép Position Hold; `CANDIDATE` hoặc `STABLE` được dùng cho `LandingDetector`. |
| `median_m` | `float` ($\text{m}$) | Trung vị của cửa sổ 5 mẫu ToF gần nhất (chống nhiễu gai). | **Có**: dùng làm chiều cao dự phòng cho `LandingDetector` khi `projection_available == false`. |
| `projected_m` | `float` ($\text{m}$) | Chiều cao thẳng đứng sau khi chiếu `median_m` theo $\cos(\text{roll})\cos(\text{pitch})$ tại đúng `time_us` của mẫu ToF. | **Có**: ưu tiên dùng làm chiều cao `h` tính vận tốc Flow và kiểm tra ngưỡng độ cao Position Hold / chạm sàn `LandingDetector`. |
| `projection_available` | `bool` | `true` khi tra được góc nghiêng trong `tof_attitude_history` và độ nghiêng hợp lệ. | **Có**: bắt buộc `true` để bật Position Hold (`reasons` bit `2`). |

---

## 3. Vận tốc Optical Flow đã bù Gyro & Lever Arm (`flow_comp` — kiểu `FlowCompensation` trong `types.h`)
*Nguồn cập nhật:* `control_task` gọi `flow_comp_update()` $\rightarrow$ `flow_comp_process()`.

| Biến / Trường | Kiểu & Đơn vị | Ý nghĩa | Tham gia điều khiển? |
| :--- | :--- | :--- | :--- |
| `height_m` | `float` ($\text{m}$) | Chiều cao ToF thực tế được dùng để quy đổi vận tốc Flow (ưu tiên `projected_m`, fallback `raw_m`, `distance_m`, hoặc `1.0 m`). | **Gián tiếp**: nhân trực tiếp vào công thức tính `flow_x_mps`, `flow_y_mps`. |
| `flow_x_mps`, `flow_y_mps` | `float` ($\text{m/s}$) | Vận tốc quang lưu thô (đã lọc median 3 mẫu, trừ bias, đổi sang hệ thân **forward / right**) tại độ cao `height_m`. | **Gián tiếp**: bước trung gian trước khi trừ gyro. |
| `gyro_x_mps`, `gyro_y_mps` | `float` ($\text{m/s}$) | Vận tốc ảo do drone xoay góc (`-q * h` và `+p * h`), lấy gyro trung bình từ `flow_gyro_history` có bù trễ `MTF_FLOW_DELAY_US` ($15\text{ ms}$). | **Gián tiếp**: dùng để khử thành phần quay khỏi `flow_x/y_mps`. |
| `residual_x_mps`, `residual_y_mps` | `float` ($\text{m/s}$) | Vận tốc tịnh tiến tại mắt cảm biến sau khi trừ thành phần quay gyro (`flow - gyro`). | **Gián tiếp**: bước trung gian trước khi bù cánh tay đòn. |
| `velocity_x_mps`, `velocity_y_mps` | `float` ($\text{m/s}$) | Vận tốc tịnh tiến tại **trọng tâm drone (CG)** theo trục **tiến (`x`) / phải (`y`)** sau khi bù Lever Arm (`MTF_LEVER_X/Y/Z_M`). | **Có**: là đầu vào hiệu chỉnh cho `imu_flow_shadow`, và là **đầu vào fallback** cho `position_hold_shadow` khi `imu_flow_shadow` chưa `valid`. |
| `velocity_experimental` | `bool` | `true` khi `height_valid == true` và mẫu Flow chưa quá hạn $200\text{ ms}$. | **Có**: điều kiện để `imu_flow_shadow_update()` chấp nhận mẫu Flow (`quality_ok`). |
| `flow_shadow_reasons` | `uint32_t` (bitmask) | Tập hợp cờ lỗi của tầng Flow/ToF/Gyro (`1`: quality/status Flow, `2`: ToF, `4`: Gyro, `8`: rớt frame, `16`: dt lỗi, `32`: NaN/Inf). | **Có**: phải `== 0` mới cho phép Position Hold và mới cho phép `imu_flow_shadow` nhận mẫu Flow. |

---

## 4. Bộ ước lượng hợp nhất IMU + Flow 500 Hz (`imu_flow_shadow_telemetry` — kiểu `horizontal_imu_flow_estimator::Status`)
*Nguồn cập nhật:* `control_task` (500 Hz) gọi `imu_flow_shadow_update()` $\rightarrow$ `Estimator::update(imu, sample)`.

| Biến / Trường | Kiểu & Đơn vị | Ý nghĩa | Tham gia điều khiển? |
| :--- | :--- | :--- | :--- |
| `valid` | `bool` | `true` khi đã nhận ít nhất 1 mẫu Flow hợp lệ và tuổi mẫu Flow $\le 200\text{ ms}$. | **Có**: quyết định `position_shadow_update()` chạy ở **500 Hz** bằng `vx_mps/vy_mps` hay fallback về `flow_comp`. |
| `vx_mps`, `vy_mps` | `double` ($\text{m/s}$) | Vận tốc ngang dự đoán bằng gia tốc IMU (500 Hz) và hiệu chỉnh bằng Flow (`kFlowGain = 0.1`) trong **hệ tọa độ world nằm ngang**. | **Có (chính)**: khi `valid == true`, được xoay ngược `-yaw_rad` về hệ thân `(vx_body, vy_body)` và đưa vào `position_hold_shadow::Controller` ở **500 Hz**. |
| `x_m`, `y_m` | `double` ($\text{m}$) | Vị trí ước lượng trong hệ world của estimator (tích phân từ `vx_mps`, `vy_mps`). | **Telemetry**: chỉ dùng để theo dõi/log (`DEBUG_IMU_FLOW_SHADOW`); Position Hold hiện vẫn tự tích phân `x_m, y_m` nội bộ trong `position_hold_shadow`. |
| `yaw_rad` | `double` ($\text{rad}$) | Góc hướng (heading) tích phân từ gyro để chiếu gia tốc/vận tốc giữa hệ thân và hệ world. | **Có**: dùng để xoay `(vx_mps, vy_mps)` từ world frame về body frame cho `position_hold_shadow`. |
| `innovation_x_mps`, `innovation_y_mps` | `double` ($\text{m/s}$) | Độ lệch (`Flow - vx_pred`) tại lần hiệu chỉnh Flow gần nhất. | **Telemetry**: dùng để đánh giá độ khớp giữa IMU và Flow (kiểm tra bias accel ngang). |
| `reason`, `flow_age_us`, `flow_accepted`, `flow_rejected` | `Reason`, `uint64_t` | Lý do trạng thái hiện tại, tuổi mẫu Flow cuối và thống kê số frame nhận/loại. | **Telemetry**: phục vụ chẩn đoán khi test log. |

---

## 5. Bộ điều khiển giữ vị trí (`position_shadow_telemetry` — kiểu `PositionShadowTelemetry` trong `types.h`)
*Nguồn cập nhật:* `control_task` (500 Hz) gọi `position_shadow_update()`.

| Biến / Trường | Kiểu & Đơn vị | Ý nghĩa | Tham gia điều khiển? |
| :--- | :--- | :--- | :--- |
| `requested` | `bool` | `true` khi `armed` và công tắc mode đang đặt ở `MODE_ALT_HOLD`. | **Có**: đầu vào kích hoạt `position_hold_state::StateMachine`. |
| `active` | `bool` | `true` khi `StateMachine` đã qua `500 ms` (`QUALIFY_US`) ổn định và đang ở trạng thái `State::active`. | **Có**: khi `true` (và buông cần Roll/Pitch), `mode_alt_hold()` chuyển sang điều khiển góc bằng Position Hold. |
| `reasons` | `uint32_t` (bitmask) | Tổng hợp toàn bộ lý do chưa/không giữ vị trí (gồm `flow_shadow_reasons` + bit `64`: Flow quá hạn, `128`: chưa request/mất RC, `256`: controller invalid, `512`: `flight_mode != ALT_HOLD`, `1024`: chưa đạt pha `flying` hoặc `flow_height_allowed == false`). | **Có**: phải `== 0` để giữ trạng thái `active`. |
| `x_m`, `y_m`, `target_x_m`, `target_y_m` | `float` ($\text{m}$) | Vị trí hiện tại và vị trí mục tiêu cục bộ bên trong `position_hold_shadow::Controller`. | **Nội bộ điều khiển & Telemetry**: dùng tính sai số vị trí $\rightarrow$ vận tốc mục tiêu. |
| `roll_deg`, `pitch_deg` | `float` ($\text{độ}$) | Góc nghiêng Roll/Pitch do Position Hold tính ra (đã nhân dấu `POSITION_ROLL_RIGHT_SIGN` / `POSITION_PITCH_FORWARD_SIGN`). | **Có (trực tiếp)**: được lọc mượt (`a_pos = 0.10f`) và chuyển tiếp qua `position_transition` để làm setpoint cho `pid_tilt_roll` / `pid_tilt_pitch` trong `mode_alt_hold()`. |

---

## 6. Phát hiện hạ cánh & ngưỡng độ cao (`landing_out` — kiểu `landing_control::LandingOutput` trong `landing_detector.h`)
*Nguồn cập nhật:* `control_task` (500 Hz) gọi `landing_detector.update(landing_in)`.

| Biến / Trường | Kiểu & Đơn vị | Ý nghĩa | Tham gia điều khiển? |
| :--- | :--- | :--- | :--- |
| `phase` | `FlightPhase` (`landed=0`, `flying=1`, `landing=2`) | Pha bay hiện tại trong `MODE_ALT_HOLD` / `MODE_FAILSAFE`. | **Có (trực tiếp)**: quyết định giữ PID bay (`flying`), hạ ga mượt (`landing`), hay cắt motor (`landed`). |
| `flow_height_allowed` | `bool` | Cờ cho phép Optical Flow theo độ cao ToF (bật $\ge 0.30\text{ m}$, tắt $< 0.25\text{ m}$). | **Có**: bắt buộc `true` mới cho phép vào Position Hold (`reasons` bit `1024`). |
| `landing_throttle` | `float` ($\text{DShot/us}$) | Mức ga giảm dần theo slew rate (`100/s`) khi ở pha `landing`. | **Có**: gán trực tiếp cho `u_throttle` khi đang ở pha `landing`. |
| `entered_landed`, `entered_flying` | `bool` | Xung 1 chu kỳ báo vừa chạm sàn hoặc vừa cất cánh lại. | **Có**: `entered_landed` tự động **disarm** (`armed = false`) và bật `auto_disarmed_landed`; `entered_flying` (khi đẩy CH3 $\ge 1600$) tự **arm lại** và seed `pid_climb`. |
| `auto_disarmed_landed` | `bool` (biến toàn cục `control_task.ino`) | Ghi nhớ drone vừa tự disarm do hạ cánh (trong khi công tắc `CH_ARM` vẫn đang gạt ở nấc Arm). | **Có**: cho phép tự arm lại chỉ khi có lệnh cất cánh từ CH3 (`entered_flying`). |

---

## 7. Trạng thái bay, IMU, Altitude KF & Đầu ra điều khiển (`control_task.ino`)
*Nguồn cập nhật:* `control_task` (500 Hz).

| Biến / Trường | Kiểu & Đơn vị | Ý nghĩa | Tham gia điều khiển? |
| :--- | :--- | :--- | :--- |
| `roll_deg`, `pitch_deg` | `float` ($\text{độ}$) | Góc nghiêng đã lọc từ `imu_update()`. | **Có**: phản hồi cho PID góc (`pid_tilt_*`), tính `acc_earth_z_g`, lưu vào `tof_attitude_history`, `imu_flow_shadow`. |
| `rate_roll_dps`, `rate_pitch_dps`, `rate_yaw_dps` | `float` ($\text{độ/s}$) | Vận tốc góc từ gyro IMU. | **Có**: phản hồi cho PID tốc độ góc (`pid_rate_*`), lưu vào `flow_gyro_history`, đầu vào cho `imu_flow_shadow`. |
| `acc_earth_z_g` | `float` ($\text{g}$) | Gia tốc thẳng đứng theo hệ đất (đã trừ $1\text{ g}$). | **Có**: đầu vào dự đoán cho `alt_kf_update()`. |
| `alt_kf_get_altitude_cm()`, `alt_kf_get_climb_cms()` | `float` ($\text{cm}$, $\text{cm/s}$) | Độ cao và vận tốc lên/xuống từ Kalman Filter 3 trạng thái (**chỉ dùng Baro BMP388 + `acc_earth_z_g`**, không dùng ToF). | **Có**: `climb_cms` làm phản hồi cho `pid_climb()` (điều khiển ga `u_throttle` trong `MODE_ALT_HOLD`/`MODE_FAILSAFE`) và điều kiện `vz_cms` trong `LandingDetector`. |
| `roll_sp_deg`, `pitch_sp_deg`, `yaw_rate_sp_dps`, `climb_sp_cms` | `float` | Giá trị đặt mong muốn từ tay cầm RC (`rc_fetch_and_map()`). | **Có**: setpoint cho các vòng PID (`roll_sp_deg`/`pitch_sp_deg` bị thay thế bởi Position Hold khi `hold_engaged`). |
| `u_throttle`, `u_roll`, `u_pitch`, `u_yaw` | `int`, `float` | Tín hiệu điều khiển đầu ra của bộ PID trước khi trộn (mixer). | **Có**: đưa thẳng vào mixer tính `esc_1 .. esc_4` xuất DShot600. |
