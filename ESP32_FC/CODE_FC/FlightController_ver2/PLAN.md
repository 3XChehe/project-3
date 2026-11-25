# Kế hoạch xây dựng lại flight controller ESP32

> Trạng thái: **đang thực hiện giai đoạn 0**: đã đối chiếu cấu hình trong mã cũ và ghi yêu cầu do người dùng xác nhận; chưa kiểm tra trực tiếp phần cứng, chưa triển khai hoặc kiểm thử firmware mới. Các cấu hình, ngưỡng và thuật toán đề xuất chưa được xác nhận an toàn để bay.

## 1. Mục tiêu và phạm vi

Xây dựng lại từ đầu flight controller quad-X trên ESP32, theo trình tự: giao tiếp và hiệu chuẩn cảm biến → đóng dấu thời gian và kiểm tra chất lượng dữ liệu → lọc và ước lượng trạng thái → tiếp nhận lệnh và quản lý an toàn → máy trạng thái bay → điều khiển → mixer → ESC. Mỗi tầng phải có dữ liệu đầu vào/đầu ra, đơn vị, tần số, điều kiện hợp lệ và bài kiểm thử riêng; không chuyển trực tiếp các thông số cũ sang hệ mới khi chưa kiểm chứng.

Phần cứng giữ nguyên: ESP32 WROOM32, ICM-20602 qua SPI, BMP388 qua I2C, MTF-01 qua UART, receiver CRSF và ESC DShot600. **Chỉ cập nhật firmware**: giữ nguyên sơ đồ chân, cách lắp IMU/MTF-01, thứ tự và chiều quay động cơ của bản cũ; không yêu cầu hàn lại hoặc đổi hướng lắp. Vẫn kiểm tra hành vi thực tế an toàn trước khi thử bay; việc giữ nguyên cấu hình không chứng minh cảm biến hoặc motor không có lỗi.

### Nguồn khảo sát

- Firmware đang khảo sát: [DroneFC_CRSF_DShot_ManualAcc](../DroneFC_CRSF_DShot_ManualAcc/), bao gồm cả thay đổi chưa commit tại thời điểm khảo sát.
- [Tài liệu tự học](../../Tài%20liệu%20kèm%20theo/TAI_LIEU_TU_HOC.docx): các §0–7 và §9.2 giải thích nhiễu, cấu hình cảm biến, Kalman, task, PID và mixer. **Tài liệu chủ yếu mô tả KyThuatUAV_FC_level_1 cũ**, dùng PWM/SBUS và mô hình cao độ hai trạng thái; không mặc định áp dụng cho firmware CRSF/DShot/MTF-01 hiện tại.
- Datasheet ICM-20602 và BMP388 trong [thư mục datasheet](../../Tài%20liệu%20kèm%20theo/datasheet/). Xác minh tài liệu giao thức MTF-01 và ESC theo đúng phiên bản phần cứng khi triển khai.

### Phần cứng và hướng giữ nguyên

Theo [cấu hình bản cũ](../DroneFC_CRSF_DShot_ManualAcc/DroneFC_CRSF_DShot_ManualAcc.ino#L58-L88), không thay đổi dây hoặc hướng lắp:

| Thiết bị | Kết nối giữ nguyên |
|---|---|
| ESC M1, M2, M3, M4 | GPIO27, GPIO26, GPIO25, GPIO33 tương ứng; DShot600. |
| ICM-20602 | CS GPIO5; SCK GPIO18; MOSI GPIO23; MISO GPIO19; LED hiệu chuẩn GPIO14. |
| BMP388 | SDA GPIO21, SCL GPIO22; địa chỉ I2C cấu hình `0x76`. |
| CRSF RP3 | ESP32 RX GPIO16 nối TX receiver; ESP32 TX GPIO17 nối RX receiver. |
| MTF-01 | ESP32 RX GPIO4 nối TX MTF-01; GPIO13 là TX dự phòng, hiện không dùng. |

| Motor | Vị trí trên khung | Chiều quay theo cấu hình cũ |
|---|---|---|
| M1 | Sau phải | CW |
| M2 | Trước phải | CCW |
| M3 | Sau trái | CCW |
| M4 | Trước trái | CW |

**IMU:** giữ nguyên hướng gắn vật lý và ánh xạ bản cũ: gyro X → roll, Y → pitch, Z → yaw; accel X/Y/Z giữ nguyên, góc roll dựa vào Y/Z và pitch dựa vào X/Z với dấu như [imu_icm20602.ino:264–289](../DroneFC_CRSF_DShot_ManualAcc/imu_icm20602.ino#L264-L289). Các offset hiện tại là X `+0,030745 g`, Y `−0,00625 g`, Z `+0,03507375 g`: giữ làm mốc tham chiếu, kiểm tra/hiệu chuẩn lại nếu số đo cho thấy cần, không mặc định chứng nhận còn chính xác.

**MTF-01:** theo hướng người dùng cung cấp cho module đang lắp, chuyển động drone tiến → `−Y`, lùi → `+Y`, phải → `+X`, trái → `−X`. Bản cũ mô tả hệ thân X tiến, Y phải, Z xuống; do đó phép đổi trục chuyển động ngang từ MTF sang thân là `body_X = −MTF_Y`, `body_Y = +MTF_X`. Đây là ánh xạ hướng chuyển động do người dùng cung cấp, **không tự khẳng định dấu của giá trị optical-flow raw**, vì firmware cũ còn có bước bù quay và quy ước đơn vị flow chưa thống nhất. Kiểm tra bằng dịch chuyển tịnh tiến và quay riêng khi tháo cánh, trước khi dùng cho điều khiển. Lever arm cũ theo thân là `(0,06666; 0,00175; 0,02173) m` tính từ IMU; giữ làm cấu hình tham chiếu, không đổi lắp đặt.

### Giai đoạn 0 — đặc tả triển khai và kiểm tra

**Phạm vi đã chốt theo yêu cầu:** nâng cấp firmware trên đúng phần cứng và cách lắp cũ; không có Angle mode độc lập; Alt Hold là chế độ cơ bản, Position Hold có một channel riêng; không kiểm tra WHO_AM_I/chip ID IMU và baro. Ghi nhận cấu hình cũ dưới đây từ mã, không coi là kết quả đo thực tế.

| Hạng mục | Đặc tả giai đoạn 0 | Nguồn/trạng thái |
|---|---|---|
| Thân máy | X dương hướng mũi, Y dương sang phải, Z dương hướng xuống, theo chú thích lever arm cũ. | [Cấu hình cũ](../DroneFC_CRSF_DShot_ManualAcc/DroneFC_CRSF_DShot_ManualAcc.ino#L172-L179); chưa test chuyển động trên máy thật. |
| IMU | Giữ hướng lắp và ánh xạ raw X/Y/Z như cũ; gyro X/Y/Z tương ứng roll/pitch/yaw. Accel sau offset dùng `roll = atan(ay/sqrt(ax²+az²))`, `pitch = −atan(ax/sqrt(ay²+az²))`. Không tự đổi dấu/swap trục. | [Mã IMU](../DroneFC_CRSF_DShot_ManualAcc/imu_icm20602.ino#L264-L289); phép gán này không tự chứng minh chiều vật lý của từng trục sensor. |
| Góc và gia tốc đứng | Giữ dấu roll/pitch theo biểu thức cũ; trục độ cao của estimator và dấu gia tốc riêng phải đối chiếu công thức cũ trước khi chuyển đổi. Không đồng nhất Z thân hướng xuống với độ cao hướng lên. | [Vòng điều khiển cũ](../DroneFC_CRSF_DShot_ManualAcc/control_task.ino); cần test dấu và trọng lực khi đứng yên, nghiêng và chuyển động. |
| MTF-01 | Tiến −Y, lùi +Y, phải +X, trái −X; ánh xạ hướng chuyển động sang hệ thân: `X_body=−Y_MTF`, `Y_body=X_MTF`. | Hướng do người dùng cung cấp; dấu raw optical-flow, độ trễ và bù quay chưa kiểm chứng. |
| Mixer cũ | M1 `T+Y−R+P`, M2 `T−Y−R−P`, M3 `T−Y+R+P`, M4 `T+Y+R−P`, trong đó `Y` là lệnh yaw, không phải tọa độ thân. | [Mixer cũ](../DroneFC_CRSF_DShot_ManualAcc/control_task.ino#L304-L316); chú thích pitch không khớp dấu công thức. Giữ làm tham chiếu, **không chốt chiều hiệu chỉnh vật lý** đến khi test riêng không cánh. |
| RC cũ | CH1 roll, CH2 pitch, CH3 throttle, CH4 yaw, CH5 arm; bản cũ dùng CH6 chọn mode. | [Cấu hình RC cũ](../DroneFC_CRSF_DShot_ManualAcc/DroneFC_CRSF_DShot_ManualAcc.ino#L90-L107). Ver 2 chưa chốt channel Position Hold; không tự giả định CH6. |
| Link và nguồn | SPI IMU 10 MHz; I2C baro 400 kHz; CRSF 420000 baud; MTF UART 115200 baud; ESC DShot600. Bộ cũ mô tả RS2205 2300KV, khung/cánh 5 inch, pin 3S 2200 mAh. | Tham chiếu mã cũ, không phải kết quả kiểm kê phần cứng hiện tại. |
| Toolchain | Arduino/ESP32 và API phù hợp DShot/RMT; tài liệu cài đặt cũ đề xuất ESP32 core 2.0.17 cho sketch cũ, không tự coi là phiên bản đã cài hoặc đã tương thích ver 2. | [Hướng dẫn cũ](../../Tài%20liệu%20kèm%20theo/HUONG_DAN_CAI_DAT.md); chốt qua build thực tế ở giai đoạn 1. |

**Ma trận an toàn tối thiểu để thiết kế và kiểm thử:**

| Tình huống | Yêu cầu/giới hạn cho ver 2 | Bằng chứng còn thiếu |
|---|---|---|
| Boot, disarm, reset | Motor phải ở trạng thái dừng theo DShot; không arm tự động. | Thử ESC thực, mất nguồn/reset; tháo cánh. |
| IMU lỗi, dữ liệu không mới hoặc không hữu hạn | Không arm khi chưa có dữ liệu và hiệu chuẩn đáng tin. Đang bay: áp dụng phương án sự cố riêng; không suy ra an toàn chỉ từ ID. | Fault injection và quyết định xử lý khi đang bay. |
| Baro/ước lượng cao độ không hợp lệ | Không cho phép vận hành Alt Hold dựa trên số liệu stale; không tự giả định có Angle mode dự phòng. | Xác định và thử chiến lược sự cố khi đang bay trước thử bay. |
| Flow/ToF không hợp lệ | Không kích hoạt hoặc phải thoát Position Hold; duy trì Alt Hold chỉ khi dữ liệu cao độ còn hợp lệ. | Kiểm tra lỗi, báo trạng thái và chuyển đổi không giật. |
| Mất RC, watchdog hoặc lỗi timing | Phải phát hiện và có hành động theo trạng thái/khả năng cảm biến; không coi việc cắt motor trên không hoặc tự hạ là an toàn mặc định. | Chính sách và thử nghiệm riêng, bao gồm hành vi ESC khi mất tín hiệu. |
| Kiểm tra motor | Chỉ test khi tháo cánh, có người giám sát và phương án ngắt nguồn/khẩn. | Đối chiếu chiều quay, thứ tự và phản ứng; chưa thực hiện. |

**Cổng giai đoạn 0:** bảng GPIO, trục và phần cứng đã đối chiếu nguồn và yêu cầu người dùng; chưa kiểm tra vật lý. Channel Position Hold, hành vi stick, cất/hạ tự động, chính sách failsafe trên không, công tắc/ngắt khẩn thực tế và môi trường thử vẫn chưa chốt; không được đánh dấu các mục đó đã xác nhận. Các mục này không ngăn chuẩn bị nền tảng không chạy motor ở giai đoạn 1, nhưng phải chốt và kiểm thử trước khi kích hoạt chức năng liên quan hoặc thử bay.

## 2. Phân tích firmware hiện tại

### 2.1. Luồng dữ liệu tổng quát

1. Task điều khiển đọc IMU → bù offset → lọc góc roll/pitch → tính gia tốc trục đứng → dự đoán Kalman cao độ.
2. Task riêng đọc barometer; vòng điều khiển hiệu chỉnh Kalman khi có **mẫu baro mới** và hợp lệ. MTF-01 được đọc trong task baro và xử lý riêng.
3. Nhận RC, xác định arm/chế độ/failsafe → tính điều khiển góc/tốc độ góc hoặc tốc độ đứng → mixer quad-X → gửi DShot.
4. Cấu hình và task: [file chính](../DroneFC_CRSF_DShot_ManualAcc/DroneFC_CRSF_DShot_ManualAcc.ino); vòng điều khiển: [control_task.ino](../DroneFC_CRSF_DShot_ManualAcc/control_task.ino); cấu trúc chia sẻ: [types.h](../DroneFC_CRSF_DShot_ManualAcc/types.h).

### 2.2. Cảm biến và cấu hình dữ liệu

| Thành phần | Cấu hình/hoạt động thực tế trong mã | Lý do, giới hạn và việc phải xác minh |
|---|---|---|
| IMU ICM-20602 | SPI 10 MHz; gyro ±2000 °/s, accel ±16 g; DLPF gyro `0x06`, accel `0x05`; gyro lấy trung bình hai lô 500 mẫu lặp đến khi ổn định; offset accel đặt cố định. Xem [imu_icm20602.ino](../DroneFC_CRSF_DShot_ManualAcc/imu_icm20602.ino) và cấu hình trong file chính. | Thang đo lớn giúp giảm bão hòa nhưng đánh đổi độ phân giải; DLPF giảm nhiễu song tăng trễ pha. Tài liệu Word §2, §9.2 nêu gyro khoảng 5,1 Hz, accel khoảng 10 Hz cho cấu hình được mô tả; xác nhận thanh ghi và tần số theo datasheet, đo trễ/rung trên board thực. Offset cố định phải được hiệu chuẩn lại theo cảm biến và hướng lắp. |
| Baro BMP388 | I2C 400 kHz; ODR 50 Hz, pressure OSR ×8, temperature OSR ×1, IIR 3; bù theo hệ số nhà máy; chỉ cập nhật khi data-ready; dùng tối đa 50 mẫu đặt mốc. Xem [baro_bmp388.ino](../DroneFC_CRSF_DShot_ManualAcc/baro_bmp388.ino). | Word §3 tính thời gian đo xấp xỉ 18,97 ms so với chu kỳ 20 ms: có lọc nhiễu nhưng biên thời gian hẹp. Kiểm tra lại theo datasheet và timing thực. Không hiệu chỉnh bộ ước lượng nhiều lần với cùng mẫu đo. |
| MTF-01 | UART 115200, gói MicoLink 0x51, checksum, timestamp tại lúc FC nhận; có xử lý ToF, flow, bù quay/lever arm và kiểm tra quality/stale. Xem [mtf01.ino](../DroneFC_CRSF_DShot_ManualAcc/mtf01.ino) và [control_task.ino](../DroneFC_CRSF_DShot_ManualAcc/control_task.ino). | Hiện **chưa đóng vòng điều khiển bằng flow**. Chú thích đơn vị flow có chỗ không thống nhất: không giả định pixel/frame hay cm/s là đúng; phải đối chiếu giao thức và đo thật, kể cả trục, tỷ lệ, timestamp, độ trễ và khoảng đo ToF. |
| CRSF/ESC | Nhận CRSF; xuất DShot600 qua RMT; motor quad-X và giới hạn đầu ra tại [control_task.ino](../DroneFC_CRSF_DShot_ManualAcc/control_task.ino), [esc_dshot.ino](../DroneFC_CRSF_DShot_ManualAcc/esc_dshot.ino). | Xác minh chân, thứ tự motor, chiều quay và dấu moment trên khung thật; mapping nội bộ sang DShot không được coi là đơn vị lực đẩy vật lý. |

### 2.3. Nhiễu, sigma và lọc hiện tại

- **Góc:** hai Kalman 1D kết hợp góc từ accel và gyro cho roll/pitch; mã dùng σ gyro `1 °/s`, σ góc accel `3°`, `dt` cố định `2 ms` ([imu_icm20602.ino](../DroneFC_CRSF_DShot_ManualAcc/imu_icm20602.ino)). Word §4.1 giải thích ưu tiên gyro ngắn hạn vì accel còn chứa gia tốc chuyển động; tài liệu ước tính hằng số thời gian khoảng 3 s cho mô hình cũ. Các giả định nhiễu trắng và góc nhỏ không luôn đúng; rung cánh quạt có thể là nhiễu có màu. Không có ước lượng yaw tuyệt đối.
- **Cao độ:** Kalman trạng thái `[z, vz, bias gia tốc]`, đơn vị cm, cm/s, cm/s²; predict bằng gia tốc đứng, correct khi baro có mẫu mới. Mã đặt σ gia tốc `20 cm/s²`, σ baro `30 cm`, σ drift bias `0,05 cm/s² mỗi bước`; dựng Q theo mô hình và R bằng bình phương σ baro ([altitude_kf.ino](../DroneFC_CRSF_DShot_ManualAcc/altitude_kf.ino)). Chú thích giải thích đây là các lựa chọn heuristic để điều chỉnh phản ứng bộ lọc, **không phải kết quả đo nhiễu**.
- Word §4.3–4.4 mô tả bộ lọc cũ hai trạng thái với σ gia tốc 4 cm/s² và σ baro 30 cm, đồng thời nêu vấn đề cập nhật lặp cùng mẫu baro. Không sao chép các giá trị ấy hoặc quy tắc tăng σ theo √10 như một kết luận vật lý: Q/R phụ thuộc mô hình nhiễu, đơn vị, dt và cách rời rạc hóa.
- Gia tốc đứng phụ thuộc attitude, hiệu chuẩn và trọng lực; sai lệch nhỏ gây drift vận tốc/cao độ. Nhiễu, bias, rung động, độ trễ và động lực thực là các vấn đề khác nhau, không xử lý chỉ bằng tăng sigma.

### 2.4. Task, điều khiển, trạng thái

| Khối | Hiện tại | Điểm cần chú ý |
|---|---|---|
| FreeRTOS | CTRL core 1 ưu tiên 5, chu kỳ 2 ms; RC core 0 ưu tiên 4, 2 ms; BARO core 0 ưu tiên 2, 10 ms; dữ liệu chia sẻ qua mutex lấy không chờ. | Baro task còn xử lý MTF và debug; phải đo worst-case, jitter, bỏ mẫu và khóa; `DT_CTRL` hiện là hằng số, không phản ánh jitter thực. Word §1 khuyến nghị chu kỳ đều và tránh Serial trong đường điều khiển, nhưng số thời gian trong tài liệu là ước tính của bản cũ. |
| Điều khiển attitude | Roll/pitch: vòng góc ngoài → PID tốc độ góc trong; yaw là rate PID. Tham số rate roll/pitch `0,5/1,4/0,03`, yaw `1/10/0`, góc `10/0/0`. | [pid.ino](../DroneFC_CRSF_DShot_ManualAcc/pid.ino) tích phân hình thang, có giới hạn; thành phần D và tác động bão hòa cần đánh giá. Các gain không phải thông số đã xác nhận cho bản mới. |
| Cao độ | ALT_HOLD điều khiển **tốc độ lên/xuống** bằng PI `3/15/0`; không có vòng giữ vị trí cao độ tuyệt đối. | Không đồng nhất chế độ này với giữ độ cao tuyệt đối; cần định nghĩa lại setpoint, hover throttle và cách chuyển mode. |
| Trạng thái | Có `armed`, ANGLE, ALT_HOLD, FAILSAFE; **chưa có** LANDED → TAKEOFF → FLY → LANDING → LANDED. | Arm yêu cầu RC hợp lệ, cạnh chuyển công tắc và ga thấp. Mất RC khi armed chọn hạ nếu baro có mặt lúc khởi động, nếu không thì disarm; đây không đảm bảo baro còn healthy. |
| Mixer | Công thức quad-X, sau đó clamp từng motor. | Chú thích chiều pitch có vẻ không khớp dấu công thức; phải tự xác minh quy ước lực/moment và thử không cánh trước khi dùng. Clamp riêng từng motor có thể làm sai tỉ lệ moment khi bão hòa. |

### 2.5. Rủi ro cụ thể cần xử lý trong bản mới

1. Người dùng cho biết quá trình khò khi hàn có thể liên quan đến việc ID IMU/baro đọc không đúng, dù cảm biến vẫn cho dữ liệu. Nguyên nhân này **chưa được xác minh**: không kết luận thanh ghi định danh đã hỏng chỉ từ hiện tượng đó. Theo yêu cầu, firmware mới **không kiểm tra WHO_AM_I/chip ID và không khóa theo ID**; thay vào đó đánh giá giao tiếp, cấu hình, tính mới, độ hợp lý, hiệu chuẩn và sức khỏe dữ liệu. Việc bỏ kiểm tra ID có thể che giấu sai linh kiện hoặc hư hỏng; dữ liệu hợp lý cũng không chứng minh cảm biến hoàn toàn khỏe, nên cần kiểm thử tĩnh/động và lỗi trước khi bay. Bản cũ cảnh báo nhưng vẫn trả true với WHO_AM_I sai ([imu_icm20602.ino:97–107](../DroneFC_CRSF_DShot_ManualAcc/imu_icm20602.ino#L97-L107)).
2. Failsafe mất RC dùng sự hiện diện baro lúc khởi động thay vì bảo đảm baro **còn mới và hợp lệ**; lỗi baro trong lúc bay phải có phương án riêng được kiểm chứng.
3. Thông số Kalman và PID hiện tại có lý giải nhưng chưa có bằng chứng đo/kiểm thử đủ để chuyển nguyên sang hệ mới.
4. Không xem ToF/flow, yaw tuyệt đối, tự cất cánh hay tự hạ là tính năng đã hoạt động chỉ vì đã có parser hoặc công thức thí nghiệm.

## 3. Kiến trúc dự kiến cho firmware mới

### 3.1. Quy ước chung và hợp đồng dữ liệu

- Giữ quy ước IMU/motor và hướng lắp cũ; định nghĩa rõ hệ trục body và world, dấu roll/pitch/yaw, chiều trục đứng, trọng lực, thứ tự quaternion/Euler và phép đổi trục MTF → body; viết test dấu riêng. Đề xuất SI nội bộ: m, m/s, m/s², rad, rad/s, giây; chuyển đổi chỉ ở ranh giới driver/telemetry.
- Mỗi mẫu cảm biến: giá trị đã gắn đơn vị, timestamp monotonic, số thứ tự, cờ hợp lệ/quality và lý do lỗi. Phân biệt thời điểm cảm biến đo, thời điểm FC nhận và thời điểm xử lý; nếu chưa biết độ trễ thì đánh dấu chưa biết.
- Tách cấu hình vật lý, hiệu chuẩn theo thiết bị, tham số bộ lọc và gain điều khiển; có đơn vị, giới hạn, phiên bản, nguồn giá trị và cách khôi phục cấu hình an toàn. Không ghi nhầm giá trị giả lập thành cấu hình bay.
- Đầu ra ước lượng gồm attitude/rate, độ cao, vận tốc đứng, bias khi được ước lượng; kèm tuổi dữ liệu, health và độ bất định phù hợp. Không công bố vị trí/yaw tuyệt đối nếu không quan sát được.
- Phân biệt dữ liệu thô, sau hiệu chuẩn, sau lọc và trạng thái ước lượng; dữ liệu chậm không bị giả làm mẫu mới ở mỗi vòng nhanh. Đồng bộ snapshot nhất quán, thời gian khóa ngắn, không để log hoặc giao tiếp làm chặn điều khiển.

### 3.2. Driver, hiệu chuẩn và health

1. **IMU:** không kiểm tra WHO_AM_I; kiểm tra giao tiếp, ghi/đọc lại các thanh ghi cấu hình có thể đọc, timeout, mẫu lặp/bão hòa và tần số. Hiệu chuẩn gyro khi đứng yên dựa trên đủ mẫu và độ phân tán, có timeout và báo lỗi; kiểm tra accel theo nhiều hướng, xác minh trọng lực và trục. Không arm nếu IMU không đáng tin.
2. **Baro:** không kiểm tra chip ID; kiểm tra giao tiếp, cấu hình và tính hợp lý hệ số hiệu chuẩn, mẫu mới, áp suất hợp lý, tuổi mẫu và lỗi bus; chỉ đặt mốc khi dữ liệu ổn định. Xác định tác động gió cánh quạt, nhiệt và vỏ che.
3. **ToF/flow:** xác minh checksum, giới hạn khoảng cách, tín hiệu/quality, góc nghiêng, mặt phản xạ, tuổi mẫu và tính liên tục; đối chiếu đơn vị giao thức và đo độ trễ. Bù quay và lever arm chỉ sau khi hệ trục và thời gian đã xác nhận. Bắt đầu ở chế độ quan sát, không dùng để giữ vị trí cho đến khi qua kiểm thử.
4. **RC:** kiểm tra frame, timeout, failsafe từ receiver, giới hạn và tính hợp lệ channel; xác định rõ trạng thái khi mất liên lạc và khi khôi phục.
5. Định nghĩa health theo từng chức năng: `present` khác `healthy`, `fresh`, `calibrated`; một cảm biến có thể hợp lệ cho hiển thị nhưng không đủ tin cậy cho điều khiển hoặc chuyển trạng thái.

### 3.3. Đo nhiễu và thiết kế bộ lọc

- Ghi log dữ liệu thô cùng timestamp/nhiệt độ: đứng yên ở nhiều tư thế và nhiệt độ; đo rung với motor không cánh trên bàn và sau đó trong môi trường thử có kiểm soát. Không gộp dữ liệu đứng yên với dữ liệu rung như cùng một phân phối. Kiểm tra phân bố, bias, độ lệch chuẩn, tương quan theo thời gian/phổ, outlier và độ trễ; dùng công cụ thống kê phù hợp, không giả định nhiễu trắng chỉ vì dễ tính.
- Từ mẫu thực, xác định σ ở đúng đại lượng và đơn vị; với nhiễu mật độ phổ hoặc random walk phải rời rạc hóa theo **đúng mô hình và dt**, không nhầm σ với phương sai. Lập bảng nguồn, điều kiện đo, đơn vị, công thức Q/R và khoảng tin cậy; σ theo bước phải nói rõ tần số bước. Kiểm tra lại khi tần số hoặc bộ lọc phần cứng thay đổi.
- Lựa chọn DLPF/LPF hoặc notch theo phổ rung và ngân sách trễ pha; đánh giá đáp ứng và delay toàn chuỗi, không xếp chồng lọc quá mạnh. Bộ lọc D của PID được đánh giá riêng. Chọn bộ ước lượng attitude sau khi so sánh độ phức tạp, dt thực và khả năng kiểm thử; cập nhật accel theo độ tin cậy khi có gia tốc ngoài trọng lực.
- Với độ cao, đánh giá mô hình trạng thái tối thiểu và khả năng quan sát bias; predict theo IMU, correct đúng một lần cho từng mẫu baro/ToF đạt điều kiện, dùng timestamp và R phù hợp. ToF và baro không tương đương: ToF đo khoảng cách đến bề mặt theo hướng cảm biến; cần xử lý độ nghiêng và bề mặt trước khi coi là độ cao. Dùng innovation/residual, outlier, độ bất định và log để đánh giá; không cam kết fusion cho đến khi kiểm tra dữ liệu thực.
- Test với dữ liệu tổng hợp và log replay: đứng yên, chuyển động, rung, mất mẫu, delay, sai lệch cảm biến, outlier và dt biến thiên. Định lượng sai số và độ trễ so với dữ liệu tham chiếu; chỉ chọn sigma sau khi thỏa tiêu chí đã đặt.

#### Bảng lý do lựa chọn nhiễu và bộ lọc cho bản mới

| Thành phần | Điểm xuất phát từ firmware cũ | Lý do và đánh đổi | Cách chốt cho firmware mới |
|---|---|---|---|
| Gyro/accel DLPF | Gyro `0x06`, accel `0x05`; tài liệu mô tả xấp xỉ 5,1 Hz / 10 Hz. | Giảm nhiễu tần số cao và rung trước ước lượng; cutoff thấp làm tăng trễ pha, có thể ảnh hưởng ổn định điều khiển rate. | Giữ làm mốc so sánh, kiểm tra datasheet và đo phổ, độ trễ, đáp ứng trên phần cứng thật trước khi chọn. |
| Kalman roll/pitch | σ gyro `1 °/s`, σ góc accel `3°`, dt 2 ms. | Gyro cho đáp ứng nhanh nhưng tích phân trôi; accel tạo tham chiếu trọng lực dài hạn nhưng sai khi có gia tốc/rung. Sigma điều chỉnh mức tin tương đối vào mô hình và phép đo. | Thu log đứng yên/chuyển động, xác định noise ở đúng đơn vị; kiểm tra ảnh hưởng dt và gia tốc ngoài trọng lực. Không xem giá trị cũ là sigma đã đo. |
| Ước lượng cao độ: gia tốc | σ gia tốc `20 cm/s²` trong mô hình hiện tại. | Gia tốc giúp dự đoán giữa hai mẫu baro, nhưng bias, rung và sai attitude làm vận tốc/cao độ trôi; tăng Q làm ước lượng dựa nhiều hơn vào phép đo hiệu chỉnh. | Xác định Q từ mô hình rời rạc và log, kiểm tra innovation/drift; không áp dụng máy móc quy tắc √10 trong chú thích cũ. |
| Ước lượng cao độ: baro | σ baro `30 cm`, `R = σ²`, chỉ correct mẫu mới. | Baro có nhiễu và độ trễ; σ/R lớn làm giảm ảnh hưởng một mẫu, nhỏ làm phản ứng mạnh hơn. Dùng một mẫu nhiều lần sẽ tạo độ tin cậy giả. | Đo độ phân tán theo môi trường/nhiệt/gió cánh quạt; đánh giá sai lệch và tương quan, đặt R theo đơn vị và mô hình, chỉ correct mẫu mới hợp lệ. |
| Drift bias gia tốc | σ bias `0,05 cm/s² mỗi bước` trong bản cũ. | Cho phép ước lượng bias thay đổi theo thời gian; quá lớn khiến bias bám nhiễu, quá nhỏ khiến bù drift chậm. | Ghi rõ giả định random walk, dt và cách dựng Q; ước lượng từ log và kiểm tra khả năng quan sát, không coi giá trị heuristic là phép đo. |
| BMP388 OSR/IIR | Áp suất ×8, nhiệt độ ×1, IIR 3, ODR 50 Hz. | Trung bình và IIR giảm nhiễu áp suất nhưng tạo trễ; thời gian chuyển đổi gần chu kỳ mẫu hạn chế biên thời gian. | Đối chiếu datasheet, đo noise/timing và đáp ứng; lựa chọn dựa trên cả trễ và nhiễu, không chỉ độ mượt. |
| D-term và notch/LPF | PID rate có D; việc lọc bổ sung cần khảo sát. | Vi phân khuếch đại nhiễu; LPF/notch có thể giảm nhiễu nhưng thêm trễ và notch sai tần số có thể bất lợi. | Phân tích phổ motor trên log, đánh giá pha và phản ứng điều khiển; chỉ bổ sung khi dữ liệu chứng minh cần. |
| ToF và optical flow | Có quality, kiểm tra stale và bù quay ở mức thử nghiệm. | Khoảng cách/flow sai khi bề mặt kém, góc lớn, quay, delay hoặc thiếu đồng bộ; lọc không sửa được sai hệ trục hay dữ liệu mất hiệu lực. | Xác nhận dấu, đơn vị, chất lượng, timestamp và điều kiện sử dụng trước; đánh giá lọc/fusion bằng log, ban đầu chỉ quan sát. |

Các giá trị và lý do trên phân biệt giữa **cấu hình hiện có**, **giải thích kỹ thuật**, và **việc cần kiểm chứng**; chưa xác nhận là thông số bay an toàn cho firmware mới.

### 3.4. Thiết kế task và thời gian

| Thành phần | Trách nhiệm | Định hướng ban đầu, chưa chốt |
|---|---|---|
| Sensor IMU + control | Đọc IMU, attitude/ước lượng cần thiết, luật điều khiển và xuất motor theo chu kỳ xác định. | Ưu tiên cao, không chặn I/O chậm hoặc log; đánh giá 500 Hz so với khả năng IMU, tick RTOS và thời gian thực thi. |
| RC | Parse CRSF, cập nhật snapshot và health. | Không phụ thuộc tốc độ điều khiển; phát hiện timeout theo timestamp. |
| Baro / MTF | Thu và kiểm tra mẫu mới, timestamp; xử lý bus không chặn đường điều khiển. | Chọn nhịp theo ODR, độ trễ và throughput đo được; cô lập lỗi thiết bị. |
| Logging/telemetry | Ghi snapshot, sự kiện và chẩn đoán. | Ưu tiên thấp, hàng đợi có giới hạn và đếm mất log; tuyệt đối không chặn task điều khiển. |

Chốt core, ưu tiên, stack, đồng bộ và scheduler **sau khi đo** WCET, jitter, deadline miss, stack watermark, tải CPU, xung đột bus và hành vi watchdog trên board thật. Dùng đồng hồ monotonic và dt đo được có kiểm soát phạm vi hợp lệ; xử lý deadline miss theo chính sách an toàn, không âm thầm tích phân với dt vô lý. Chu kỳ điều khiển và ODR phải được kiểm tra độc lập.

### 3.5. Chế độ bay và kênh RC của ver 2

- **Không có Angle mode độc lập.** Alt Hold là chế độ bay cơ bản: vòng ổn định attitude/rate vẫn cần thiết bên trong hệ điều khiển, nhưng không đồng nghĩa có một chế độ Angle để chọn.
- **Position Hold là chức năng bổ sung trên Alt Hold**, được yêu cầu bật/tắt bằng một channel RC riêng; số channel và ngưỡng công tắc chưa được quyết định, không tự mặc định là CH6. Trạng thái công tắc yêu cầu khác với trạng thái chức năng thực sự hoạt động.
- Khi bật, chỉ kích hoạt Position Hold sau khi Alt Hold, ước lượng chuyển động ngang và các cảm biến cần thiết đều hợp lệ và đủ mới; ban đầu lấy vị trí tương đối hiện tại làm mục tiêu. Khi tắt, hủy điều khiển giữ vị trí ngang và tiếp tục Alt Hold nếu còn đủ điều kiện.
- Nếu flow/ToF không đủ tin cậy, từ chối bật hoặc thoát Position Hold, báo trạng thái cho người điều khiển và quay về Alt Hold **chỉ khi ước lượng cao độ còn hợp lệ**. Nếu mất điều kiện Alt Hold, áp dụng chính sách failsafe riêng sau khi thiết kế và kiểm thử, không tự giả định có Angle mode dự phòng hoặc cắt motor giữa không trung. Không tự kích hoạt lại Position Hold sau khi dữ liệu hồi phục nếu chưa có chính sách và lệnh xác nhận rõ ràng.
- Trong khi nghiên cứu/kiểm thử MTF-01, chức năng có thể chưa sẵn sàng; không đưa dữ liệu chưa xác minh vào điều khiển kín. Cần quy định cụ thể xử lý stick ngang, deadband, đặt lại mục tiêu và chuyển chế độ không giật trước khi triển khai.

## 4. Máy trạng thái và điều kiện chuyển

Đây là thiết kế đề xuất, chưa phải các ngưỡng đã xác nhận. Tách **trạng thái bay**, **armed/disarmed**, **flight mode** và **failsafe**: không suy ra đã an toàn chỉ từ một biến. Mọi điều kiện dưới đây cần hysteresis, thời gian xác nhận, chất lượng cảm biến, timeout và hành vi khi mất tín hiệu; số cụ thể chỉ chốt sau log/kiểm thử.

| Trạng thái | Ý nghĩa và điều khiển dự kiến | Điều kiện vào/ra dự kiến |
|---|---|---|
| `LANDED` | Có bằng chứng drone đang ở mặt đất; mặc định disarmed, không phát lệnh quay khi chưa arm. Có thể arm sau preflight, nhưng arm không đồng nghĩa cất cánh. | Vào từ khởi động chỉ sau đánh giá mặt đất/khởi tạo, hoặc từ LANDING sau phát hiện chạm đất đã xác nhận. Nếu không xác định được mặt đất, đánh dấu **unknown**, không tự kết luận LANDED. |
| `TAKEOFF` | Giai đoạn bắt đầu nâng; attitude ổn định, lệnh nâng theo profile bị giới hạn, tùy chế độ điều khiển đã chọn. | Từ LANDED khi đã arm, preflight đạt, RC/mode hợp lệ và có lệnh cất cánh chủ động; với tự động phải có độ cao/vận tốc đủ tin cậy. Chuyển FLY khi có bằng chứng rời đất và duy trì trong khoảng xác nhận; hủy/timeout chuyển sang phương án an toàn đã thử nghiệm. |
| `FLY` | Đã xác nhận đang bay; Alt Hold điều khiển độ cao, ổn định attitude/rate và có thể bật Position Hold khi đủ điều kiện. | Từ TAKEOFF sau xác nhận rời đất. Khi có lệnh hạ hoặc failsafe cho phép hạ có kiểm soát → LANDING; xử lý mất cảm biến/mất RC theo bảng an toàn, không tự giả định có thể hạ. |
| `LANDING` | Giảm độ cao hoặc điều khiển hạ theo chế độ và cảm biến đủ khỏe; giới hạn setpoint, theo dõi tình trạng. | Vào từ FLY/TAKEOFF khi có lệnh hoặc chính sách failsafe phù hợp. Về LANDED chỉ khi có nhiều bằng chứng chạm đất duy trì đủ lâu; sau đó disarm theo chính sách an toàn. Có quy định hủy hạ khi lệnh hợp lệ và điều kiện cho phép. |

**Phát hiện rời đất/chạm đất:** kết hợp dữ liệu khả dụng như độ cao/ToF hợp lệ, tốc độ đứng, chuyển động IMU, đầu ra điều khiển và thời gian duy trì; kiểm tra chất lượng/tính độc lập của từng dấu hiệu. Không dùng riêng ga thấp hay |vz| nhỏ vì có thể xảy ra khi đang bay, cảm biến hỏng hoặc va chạm. Xác định cách xử lý mặt đất dốc, bề mặt phản xạ kém, lật, va chạm và mất cảm biến; nếu không đủ bằng chứng thì giữ trạng thái không chắc chắn và chọn hành động bảo thủ theo ngữ cảnh, **không tự disarm giữa không trung**.

**Preflight/arm dự kiến:** self-test; IMU hợp lệ và hiệu chuẩn; RC và công tắc ở trình tự an toàn, ga thấp; không lỗi nguồn/ESC đã có khả năng giám sát; kiểm tra trạng thái và điều kiện riêng của mode. Cảm biến không bắt buộc cho mọi mode không được âm thầm biến thành bắt buộc; ngược lại, mode tự động không được bật nếu cảm biến cần thiết không healthy. Thiết lập công tắc dừng khẩn và chính sách arm/disarm rõ ràng.

**Bảng an toàn cần thiết kế và thử riêng:** mất RC; IMU lỗi/stale; baro lỗi; ToF/flow lỗi; deadline miss/watchdog; nguồn yếu nếu có đo; đầu ra bão hòa; dữ liệu không hữu hạn; lệnh trái phép; phục hồi tín hiệu. Với từng tình huống ghi rõ phát hiện, điều kiện, hành động theo trạng thái bay, timeout, khả năng điều khiển còn lại và cách khôi phục. Không hứa tự hạ an toàn nếu thiếu ước lượng hoặc cơ cấu cần thiết; không tự động cắt motor đang bay chỉ vì một cảm biến tùy chọn lỗi. Quyết định ứng xử IMU/mất RC cần đánh giá an toàn thực tế trước thử bay.

## 5. Thuật toán điều khiển và mixer dự kiến

1. **Điều khiển attitude/rate:** chuẩn hóa lệnh RC → setpoint góc hoặc tốc độ góc; vòng ngoài attitude tạo rate setpoint, vòng trong rate PID dùng gyro đã lọc. Xác định chính xác chiều và giới hạn từng trục; yaw rate ban đầu không giả định có heading tuyệt đối. Đánh giá D trên measurement/LPF để hạn chế derivative kick và nhiễu; chống windup theo cả giới hạn PID lẫn saturation mixer.
2. **Điều khiển trục đứng:** chỉ khi ước lượng đủ tin cậy. Phân biệt rõ điều khiển tốc độ đứng và giữ độ cao tuyệt đối; nếu dùng cascade thì sai lệch độ cao → setpoint tốc độ đứng → điều khiển thrust. Giới hạn gia tốc, tốc độ, thrust; xác định hover throttle, tích phân và chuyển mode không giật. Hành vi mất baro/ToF phải theo bảng an toàn, không tiếp tục điều khiển bằng số liệu stale.
3. **Position Hold:** chức năng bắt buộc trong mục tiêu ver 2 nhưng chỉ đưa vào vòng kín sau khi xác minh flow, khoảng cách, bù quay, timing và độ tin cậy. Ước lượng vận tốc/vị trí ngang tương đối → sai lệch vị trí → vận tốc mong muốn → lệnh nghiêng giới hạn → vòng attitude/rate; đánh giá drift và ranh giới quan sát được. Không coi optical flow đơn lẻ là vị trí tuyệt đối không trôi; thiết kế chuyển đổi và xử lý stick theo mục 3.5.
4. **Mixer quad-X:** dựng ma trận từ hình học, chiều quay và quy ước dấu đã xác nhận; chuyển thrust/moment mong muốn thành bốn lệnh, xử lý bão hòa có ưu tiên điều khiển và phản hồi anti-windup. Kiểm tra riêng thứ tự motor, hướng lực, dấu roll/pitch/yaw và giới hạn DShot; không coi clamp bốn kênh là bảo toàn đầy đủ authority.
5. **ESC:** disarm gửi lệnh dừng đúng giao thức và kiểm tra hành vi ESC thực; xác minh timeout, initialisation, lỗi ngoại vi và nguồn. Motor test chỉ cho phép khi disarmed, có cơ chế ngắt và tháo cánh.
6. **Tuning:** trước hết xác minh cảm biến và timing, sau đó rate → attitude → trục đứng; chỉ tăng dần với giới hạn và điều kiện thử đã định. Không đưa gain cũ vào làm giá trị bay mặc định, không tuning tự động hoặc thử bay khi chưa có phương án an toàn.

## 6. Các giai đoạn triển khai dự kiến

| Giai đoạn | Nội dung và đầu ra | Tiêu chí hoàn thành / cổng kiểm thử |
|---|---|---|
| 0. Chốt yêu cầu | **Đang thực hiện:** đã đối chiếu sơ đồ chân và quy ước mã cũ, ghi các yêu cầu giữ nguyên của người dùng và ma trận an toàn ở đầu tài liệu. | Chưa kiểm tra phần cứng, toolchain và ngắt khẩn; các quyết định còn mở được liệt kê tại mục 7. Chưa cấp phép thử bay. |
| 1. Nền tảng | Khung firmware tối thiểu, cấu hình, đồng hồ, task/snapshot, error reporting và logging không chặn. | Build tái lập; kiểm tra timing, watchdog, tràn hàng đợi và không điều khiển motor ngoài ý muốn. |
| 2. Driver + calibration | IMU → baro → RC/ESC → MTF-01; mỗi driver độc lập với health và dữ liệu có timestamp, không kiểm tra ID IMU/baro. | Test unit parser/chuyển đổi; thử board tháo cánh, kiểm tra giao tiếp, cấu hình, dữ liệu, hướng trục, lỗi bus, ngắt sensor, RC timeout và lệnh dừng ESC. |
| 3. Đo nhiễu + estimator | Thu log thực, thiết kế và kiểm định lọc attitude/cao độ, ghi Q/R, đơn vị và độ trễ. | Replay/unit test, so sánh dữ liệu tham chiếu; xác minh mẫu mới, độ ổn định, drift, outlier và mất mẫu; ghi rõ giới hạn. |
| 4. Điều khiển + mixer | Rate, attitude, mixer và chống bão hòa; kế tiếp điều khiển đứng theo sensor health. | Test dấu và bão hòa bằng mô phỏng; motor test tháo cánh, xác minh thứ tự/chiều quay, disarm và timeout; đo deadline. |
| 5. State machine + failsafe | Máy trạng thái, guards, hysteresis, arm, chuyển mode, bảng lỗi và khôi phục. | Unit test mọi cạnh hợp lệ/không hợp lệ; fault injection RC/sensor/timing; không nhầm landed với hover hay sensor lỗi; kiểm tra chuyển mode không giật. |
| 6. Tích hợp có kiểm soát | Chạy end-to-end không cánh và thử có kiểm soát theo quy trình và địa điểm phù hợp. | Xem log, xác nhận hành vi dừng và failsafe, có người giám sát/ngắt khẩn; thử bay chỉ sau khi các cổng trước đạt và người vận hành chấp thuận. |
| 7. Position Hold và mở rộng | Xác minh ToF/flow, triển khai Position Hold qua channel riêng; tự cất/hạ theo yêu cầu. | Test giữ vị trí tương đối, bật/tắt, stick, mất/có lại flow/ToF và chuyển về Alt Hold; không kích hoạt chỉ vì đã có driver. Các chức năng tự động khác có phân tích rủi ro và test riêng. |

Các mốc tần số, sai số cho phép, thời gian xác nhận trạng thái và giới hạn điều khiển phải được định nghĩa định lượng trước khi thực hiện từng phép thử, dựa trên phần cứng và môi trường thực; kế hoạch hiện chưa đủ dữ liệu để đưa ra ngưỡng bay an toàn.

## 7. Câu hỏi và quyết định còn mở

- Channel nào và ngưỡng công tắc nào dành cho Position Hold? Khi điều khiển stick ngang thì tạm thoát giữ vị trí hay dịch chuyển mục tiêu? Quy định cách bật lại sau mất cảm biến.
- Có yêu cầu tự cất/hạ ngay không? Xác định yêu cầu vận hành, địa điểm thử và phương án ngắt khẩn.
- Sơ đồ chân, hướng lắp IMU/MTF-01, thứ tự và chiều quay motor giữ nguyên bản cũ; xác minh hành vi khi thử tháo cánh, không thay đổi phần cứng. Xác nhận phiên bản ESC/receiver/MTF-01 và tài liệu giao thức tương ứng.
- Đã có hướng chuyển động MTF do người dùng cung cấp; còn cần kiểm chứng dấu dữ liệu raw sau parser, đơn vị và độ trễ flow. ToF đo được trên những bề mặt, độ cao và góc nghiêng nào?
- Có cảm biến nguồn, giám sát ESC, thiết bị tham chiếu attitude/độ cao hay phương tiện thử mô phỏng nào? Không giả định có các phép đo này.
- Chọn cơ chế xác định LANDED/FLY và phương án mất RC/IMU/baro theo rủi ro thực tế; ngưỡng phải lấy từ log và được thử trước.
- Chọn framework/build, phiên bản ESP32 core, thư viện và lịch biểu sau khi xác minh khả năng timer/RMT/RTOS trên board.

## 8. Nguyên tắc cập nhật

Tài liệu này mô tả **hiện trạng khảo sát** và **dự định**, không phải báo cáo thử nghiệm. Sau mỗi giai đoạn, lưu bằng chứng đo, cấu hình và kết quả thử; chỉ cập nhật tài liệu Word tổng thể về những thay đổi đã kiểm thử và được người dùng xác nhận. Không sửa tài liệu Word nguồn trong bước lập kế hoạch này.
