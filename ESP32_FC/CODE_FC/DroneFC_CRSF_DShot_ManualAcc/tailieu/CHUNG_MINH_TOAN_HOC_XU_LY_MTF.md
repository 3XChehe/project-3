# Chứng minh toán học quy trình xử lý MTF-01 (ToF + Optical Flow + IMU Fusion)

Tài liệu này trình bày cơ sở toán học và động học vật rắn đứng sau toàn bộ chuỗi xử lý dữ liệu cảm biến **MTF-01** trong `DroneFC_CRSF_DShot_ManualAcc` (tương ứng với mã nguồn trong `control_task.ino`, `tof_diagnostic.h`, `horizontal_imu_flow_estimator.h`, và `position_hold_shadow.h`).

---

## 1. Hệ tọa độ và quy ước dấu

Hệ tọa độ thân máy bay (**Body Frame**, viết tắt $b$) theo chuẩn **FRD (Forward - Right - Down)**:
- Trục $+X_b$: hướng về **mũi drone** (Forward).
- Trục $+Y_b$: hướng sang **bên phải** (Right).
- Trục $+Z_b$: hướng **xuống đất** (Down).
- Vận tốc góc quanh 3 trục thân: $\boldsymbol{\omega} = [p, q, r]^T$, trong đó $p$ là roll rate (quanh $X_b$), $q$ là pitch rate (quanh $Y_b$), $r$ là yaw rate (quanh $Z_b$). Yaw dương quay $X_b \to Y_b$.

### Chuyển đổi từ hệ cảm biến MTF-01 sang hệ thân (`sensor_to_body`)
Do mắt cảm biến MTF-01 được gắn xoay $90^\circ$ so với trục thân trong `position_hold_shadow.h`:
$$\begin{bmatrix} v_{\text{flow}, X_b} \\ v_{\text{flow}, Y_b} \end{bmatrix} = \begin{bmatrix} -v_{\text{sensor}, y} \\ +v_{\text{sensor}, x} \end{bmatrix}$$

---

## 2. Chiếu độ cao ToF theo góc nghiêng (`tof_diagnostic.h`)

Cảm biến ToF đo khoảng cách dọc theo tia laser gắn cố định theo trục $+Z_b$ của thân máy bay. Gọi khoảng cách đã lọc trung vị 5 mẫu là $d_{\text{med}}$.

Trong hệ thân, vector từ tâm cảm biến đến điểm chạm sàn trên mặt đất là:
$$\mathbf{d}_b = \begin{bmatrix} 0 \\ 0 \\ d_{\text{med}} \end{bmatrix}$$

Ma trận quay từ hệ thân sang hệ đất (chỉ xét Roll $\phi$ và Pitch $\theta$ theo thứ tự quay $R_y(\theta) R_x(\phi)$) là:
$$R_y(\theta) R_x(\phi) = \begin{bmatrix} \cos\theta & \sin\theta\sin\phi & \sin\theta\cos\phi \\ 0 & \cos\phi & -\sin\phi \\ -\sin\theta & \cos\theta\sin\phi & \cos\theta\cos\phi \end{bmatrix}$$

Chiếu vector $\mathbf{d}_b$ sang hệ đất:
$$\mathbf{d}_e = R_y(\theta) R_x(\phi) \begin{bmatrix} 0 \\ 0 \\ d_{\text{med}} \end{bmatrix} = d_{\text{med}} \begin{bmatrix} \sin\theta\cos\phi \\ -\sin\phi \\ \cos\theta\cos\phi \end{bmatrix}$$

Do đó, độ cao thẳng đứng $h$ (thành phần $Z_e$) so với mặt phẳng ngang là:
$$h = d_{\text{med}} \cos\phi \cos\theta$$

---

## 3. Quy đổi Optical Flow MicoLink sang vận tốc $\text{m/s}$

Theo giao thức MicoLink, giá trị thô `flow_x_raw`, `flow_y_raw` biểu diễn **vận tốc góc quang học** quy đổi tại độ cao chuẩn $1\text{ m}$ với đơn vị $\text{cm/s @ 1m}$:
$$\omega_{\text{opt}} \approx \frac{\text{flow\_raw} - \text{bias}}{100} \quad (\text{rad/s})$$

Khi cảm biến ở độ cao thẳng đứng $h$ (mét) so với mặt đất, vận tốc dịch chuyển tuyến tính của mặt đất trong ảnh (sau lọc median 3 mẫu và nhân hệ số hiệu chỉnh `MTF_FLOW_SCALE`) là:
$$\mathbf{v}_{\text{flow}} = \frac{\text{median}_3(\text{flow\_raw}) - \text{bias}}{100} \cdot h \cdot \text{SCALE} \quad (\text{m/s})$$

---

## 4. Chứng minh bù Gyro (Angular Rate Compensation)

### Bài toán
Khi drone **đứng yên tại chỗ nhưng lắc góc** (ví dụ ngẩng mũi lên $q > 0$ hoặc nghiêng phải $p > 0$), tia nhìn của camera quét qua mặt đất nên Optical Flow vẫn sinh ra vận tốc giả (vận tốc ảo), dù trọng tâm drone không hề dịch chuyển. Ta cần tách bỏ thành phần này.

### Chứng minh động học
Xét một điểm $G$ cố định trên mặt đất nằm ngay dưới mắt cảm biến. Trong hệ thân, vector vị trí từ cảm biến tới $G$ là:
$$\mathbf{r}_g = \begin{bmatrix} 0 \\ 0 \\ h \end{bmatrix}$$

Vì điểm $G$ đứng yên trong hệ quán tính ($\mathbf{v}_{G, \text{inertial}} = \mathbf{0}$), theo công thức đạo hàm vector trong hệ quy chiếu quay với vận tốc góc $\boldsymbol{\omega} = [p, q, r]^T$:
$$\mathbf{v}_{G, \text{inertial}} = \mathbf{v}_{\text{sensor}} + \mathbf{v}_{\text{apparent}} + \boldsymbol{\omega} \times \mathbf{r}_g = \mathbf{0}$$

Trong đó $\mathbf{v}_{\text{apparent}}$ là vận tốc biểu kiến của điểm $G$ quan sát từ hệ thân (chính là phần cộng thêm vào số đo camera). Suy ra:
$$\mathbf{v}_{\text{gyro}} = \mathbf{v}_{\text{apparent}}|_{v_{\text{sensor}}=0} = -(\boldsymbol{\omega} \times \mathbf{r}_g)$$

Tính tích có hướng $\boldsymbol{\omega} \times \mathbf{r}_g$:
$$\boldsymbol{\omega} \times \mathbf{r}_g = \begin{vmatrix} \mathbf{i} & \mathbf{j} & \mathbf{k} \\ p & q & r \\ 0 & 0 & h \end{vmatrix} = \begin{bmatrix} qh - r\cdot 0 \\ r\cdot 0 - ph \\ p\cdot 0 - q\cdot 0 \end{bmatrix} = \begin{bmatrix} qh \\ -ph \\ 0 \end{bmatrix}$$

Suy ra vận tốc ảo do quay góc gây ra tại mắt cảm biến là:
$$\mathbf{v}_{\text{gyro}} = -(\boldsymbol{\omega} \times \mathbf{r}_g) = \begin{bmatrix} -q h \\ +p h \\ 0 \end{bmatrix}$$

*(Khớp với `control_task.ino`: `gyro_x_mps = -q * h`, `gyro_y_mps = p * h`.)*

Từ đó, vận tốc tịnh tiến thực của mắt cảm biến (residual) là:
$$\mathbf{v}_{\text{residual}} = \mathbf{v}_{\text{flow}} - \mathbf{v}_{\text{gyro}} = \begin{bmatrix} v_{\text{flow}, x} + qh \\ v_{\text{flow}, y} - ph \end{bmatrix}$$

> **Đồng bộ trễ (`MTF_FLOW_DELAY_US`):** Vì camera Optical Flow đo độ dịch chuyển tích phân trong khoảng thời gian giữa 2 frame $[t_{k-1}, t_k]$ và có trễ xử lý ảnh + truyền UART $\Delta t_d \approx 15\text{ ms}$, nên $(p, q, r)$ được lấy bằng **giá trị trung bình** của `flow_gyro_history` trên đoạn $[t_{k-1} - \Delta t_d,\; t_k - \Delta t_d]$:
> $$\bar{\boldsymbol{\omega}} = \frac{1}{t_k - t_{k-1}} \int_{t_{k-1} - \Delta t_d}^{t_k - \Delta t_d} \boldsymbol{\omega}(t)\,dt$$

---

## 5. Chứng minh bù Cánh tay đòn (Lever Arm Compensation)

Cảm biến MTF-01 không nằm ngay tại trọng tâm/tâm IMU (CG), mà lệch một vector cố định trong hệ thân:
$$\mathbf{L} = \begin{bmatrix} L_x \\ L_y \\ L_z \end{bmatrix} = \begin{bmatrix} \text{MTF\_LEVER\_X\_M} \\ \text{MTF\_LEVER\_Y\_M} \\ \text{MTF\_LEVER\_Z\_M} \end{bmatrix}$$

Theo công thức động học vật rắn, vận tốc tại mắt cảm biến liên hệ với vận tốc tại trọng tâm CG bởi:
$$\mathbf{v}_{\text{sensor}} = \mathbf{v}_{\text{CG}} + \boldsymbol{\omega} \times \mathbf{L}$$

Suy ra vận tốc tại trọng tâm drone:
$$\mathbf{v}_{\text{CG}} = \mathbf{v}_{\text{residual}} - (\boldsymbol{\omega} \times \mathbf{L})$$

Tính tích có hướng $\boldsymbol{\omega} \times \mathbf{L}$:
$$\boldsymbol{\omega} \times \mathbf{L} = \begin{vmatrix} \mathbf{i} & \mathbf{j} & \mathbf{k} \\ p & q & r \\ L_x & L_y & L_z \end{vmatrix} = \begin{bmatrix} q L_z - r L_y \\ r L_x - p L_z \\ p L_y - q L_x \end{bmatrix}$$

Lấy 2 thành phần ngang $(X_b, Y_b)$:
$$v_{\text{lever}, x} = q L_z - r L_y$$
$$v_{\text{lever}, y} = r L_x - p L_z$$

Vận tốc tịnh tiến tại CG (`flow_comp.velocity_x_mps`, `velocity_y_mps`) thu được là:
$$\begin{bmatrix} v_{\text{CG}, x} \\ v_{\text{CG}, y} \end{bmatrix} = \begin{bmatrix} v_{\text{residual}, x} - (q L_z - r L_y) \\ v_{\text{residual}, y} - (r L_x - p L_z) \end{bmatrix}$$

---

## 6. Chứng minh hợp nhất IMU + Flow ở 500 Hz (`horizontal_imu_flow_estimator.h`)

### 6.1. Tầng Dự đoán (Prediction — 500 Hz theo IMU)

1. **Cập nhật góc hướng $\psi$ (Yaw) từ tốc độ góc thân $(q, r)$:**
   Từ phương trình động học Euler cho góc Yaw:
   $$\dot{\psi} = \frac{q\sin\phi + r\cos\phi}{\cos\theta} \quad (\text{với } |\cos\theta| \ge 0.01)$$
   $$\psi_k = \text{wrap}_{[-\pi,\pi]}\big(\psi_{k-1} + \dot{\psi}\,\Delta t\big)$$

2. **Chiếu gia tốc thân $\mathbf{a}_b = [a_x, a_y, a_z]^T$ (đơn vị $g$) sang hệ ngang cục bộ:**
   Sử dụng 2 hàng đầu của ma trận quay $R_y(\theta) R_x(\phi)$ đã dẫn ở Mục 2:
   $$b_x = \cos\theta\, a_x + \sin\theta\sin\phi\, a_y + \sin\theta\cos\phi\, a_z$$
   $$b_y = \cos\phi\, a_y - \sin\phi\, a_z$$
   *(Lưu ý: trọng lực $\mathbf{g} = [0, 0, -1]^T g$ chiếu qua $R_y(\theta)R_x(\phi)$ có 2 thành phần ngang bằng $0$, nên gia tốc ngang $(b_x, b_y)$ tự động triệt tiêu trọng lực nếu góc $(\phi, \theta)$ chính xác).*

3. **Quay sang hệ world nằm ngang theo góc $\psi$:**
   $$\begin{bmatrix} a_{w,x} \\ a_{w,y} \end{bmatrix} = g_0 \begin{bmatrix} \cos\psi & -\sin\psi \\ \sin\psi & \cos\psi \end{bmatrix} \begin{bmatrix} b_x \\ b_y \end{bmatrix}, \quad g_0 = 9.80665\text{ m/s}^2$$

4. **Tích phân động học rời rạc ($\Delta t \approx 0.002\text{ s}$):**
   $$p_{k}^{-} = p_{k-1} + v_{k-1}\Delta t + \frac{1}{2} a_{w}\Delta t^2$$
   $$v_{k}^{-} = v_{k-1} + a_{w}\Delta t$$

### 6.2. Tầng Hiệu chỉnh (Correction — 50–100 Hz theo Optical Flow)

1. **Chiếu vận tốc Flow hệ thân $\mathbf{v}_{\text{CG}} = [v_{b,x}, v_{b,y}, 0]^T$ sang hệ world:**
   Với giả thiết vận tốc dọc trục $Z_b$ nhỏ ($v_{b,z} \approx 0$):
   $$b_{\text{flow}, x} = \cos\theta\, v_{b,x} + \sin\theta\sin\phi\, v_{b,y}$$
   $$b_{\text{flow}, y} = \cos\phi\, v_{b,y}$$
   $$\begin{bmatrix} f_x \\ f_y \end{bmatrix} = \begin{bmatrix} \cos\psi & -\sin\psi \\ \sin\psi & \cos\psi \end{bmatrix} \begin{bmatrix} b_{\text{flow}, x} \\ b_{\text{flow}, y} \end{bmatrix}$$

2. **Cập nhật kiểu Complementary Filter (`kFlowGain` $K = 0.1$):**
   Đặt sai số đổi mới (innovation) $\mathbf{i} = \mathbf{f} - \mathbf{v}_k^-$. Vận tốc sau hiệu chỉnh:
   $$\mathbf{v}_k^+ = \mathbf{v}_k^- + K(\mathbf{f} - \mathbf{v}_k^-) = (1 - K)\mathbf{v}_k^- + K\mathbf{f}$$

   **Tính chất hội tụ (hằng số thời gian):**
   Nếu $\mathbf{f}$ không đổi qua $n$ chu kỳ Flow (chu kỳ $T_{\text{flow}}$), sai số $\mathbf{e}_n = \mathbf{f} - \mathbf{v}_n^+$ giảm theo cấp số nhân:
   $$\mathbf{e}_n = (1 - K)^n \mathbf{e}_0 = e^{n \ln(1 - K)} \mathbf{e}_0$$
   Hằng số thời gian tương đương của bộ lọc là:
   $$\tau = -\frac{T_{\text{flow}}}{\ln(1 - K)} \approx \frac{T_{\text{flow}}}{K}$$
   Với $T_{\text{flow}} = 0.01\text{ s}$ ($100\text{ Hz}$) và $K = 0.1$, ta có $\tau \approx 0.095\text{ s} \approx 0.1\text{ s}$. Như vậy, ở tần số cao (ngắn hạn $< 30\text{ ms}$) vận tốc đi theo IMU mượt ở $500\text{ Hz}$, còn ở tần số thấp (dài hạn $\ge 0.1\text{ s}$) vận tốc hội tụ về Optical Flow để triệt tiêu trôi tích phân.

### 6.3. Biến đổi ngược về hệ thân cho bộ điều khiển Position Hold (`control_task.ino`)

Vì `position_hold_shadow::Controller` tính điều khiển theo hệ trục thân (tiến/phải), vận tốc world $\mathbf{v}_w^+ = [v_{w,x}, v_{w,y}]^T$ từ estimator được quay ngược một góc $-\psi$ bằng ma trận chuyển vị $R_z(\psi)^T = R_z(-\psi)$:
$$\begin{bmatrix} v_{\text{body}, x} \\ v_{\text{body}, y} \end{bmatrix} = \begin{bmatrix} \cos\psi & \sin\psi \\ -\sin\psi & \cos\psi \end{bmatrix} \begin{bmatrix} v_{w,x} \\ v_{w,y} \end{bmatrix}$$
