# CHƯƠNG 2. CƠ SỞ LÝ THUYẾT VÀ LỰA CHỌN PHƯƠNG ÁN THIẾT KẾ

## 2.1. Hệ điều hành ROS 2 Humble và giao thức truyền thông DDS

### 2.1.1. Kiến trúc phân tán của ROS 2
Khác với ROS 1 vốn phụ thuộc vào một nút quản lý tập trung (*ROS Master*), **ROS 2 (Robot Operating System 2 – phiên bản Humble Hawksbill LTS)** được xây dựng hoàn toàn trên kiến trúc phân tán dựa trên chuẩn trung gian **DDS (Data Distribution Service)**. Mỗi thực thể xử lý độc lập gọi là một **Node**, tự động phát hiện nhau trong cùng miền truyền thông (`ROS_DOMAIN_ID = 30`) mà không cần máy chủ trung gian.

Bốn cơ chế giao tiếp chính được sử dụng trong đề tài:
1. **Topic (Xuất bản / Đăng ký – bất đồng bộ):** Truyền dữ liệu cảm biến và trạng thái liên tục như `/scan`, `/scan_filtered`, `/odom`, `/imu`, `/image_raw/compressed`, `/battery_state`, `/amr/system_telemetry`, `/cmd_vel`.
2. **Service (Yêu cầu / Phản hồi – đồng bộ):** Thực thi các lệnh ngắn cần kết quả ngay như phát còi OpenCR (`/sound`), kích hoạt tái định vị toàn cục (`/reinitialize_global_localization`), lưu đồ thị bản đồ (`/slam_toolbox/serialize_map`).
3. **Action (Tác vụ dài có phản hồi tiến độ và cho phép hủy):** Điều khiển các quá trình di chuyển tự hành của Nav2 như `navigate_to_pose`, `navigate_through_poses`, `follow_waypoints` — cho phép ngắt lập tức khi nhấn `E-STOP` hoặc khi pin yếu.
4. **Parameter & QoS (Chất lượng dịch vụ):** Cấu hình động qua tệp `.yaml` và kiểm soát chính sách truyền tin: dữ liệu cảm biến tần suất cao (`/scan`, `/image_raw`, `/odom`) dùng `BEST_EFFORT` (ưu tiên độ trễ thấp, bỏ gói cũ thay vì nghẽn mạng), trong khi bản đồ tĩnh (`/map`) dùng `RELIABLE` + `TRANSIENT_LOCAL` (đảm bảo node kết nối sau vẫn nhận được bản đồ).

### 2.1.2. Lựa chọn tầng truyền thông DDS
| Tiêu chí | Fast DDS (Mặc định) | **CycloneDDS (Lựa chọn)** | RTI Connext |
|---|---|---|---|
| Mã nguồn mở | Có | **Có (Eclipse Foundation)** | Không (Thương mại) |
| Độ ổn định qua Wi-Fi đa máy (Pi 4 ↔ PC) | Khá, đôi khi kẹt gói lớn `/map`, `/image_raw` | **Rất ổn định, độ trễ thấp, ít rớt gói trên WLAN** | Cao |
| Tiêu tốn CPU/RAM trên Raspberry Pi 4 | Trung bình | **Nhẹ, phù hợp SBC tài nguyên hạn chế** | Cao |
| Tương thích Nav2 & `slam_toolbox` Humble | Tốt | **Rất tốt (được cộng đồng Nav2 khuyến nghị)** | Tốt |

Do hệ thống truyền đồng thời dữ liệu LiDAR, Odometry, TF và ảnh camera qua Wi-Fi 5 GHz, đề tài lựa chọn **`rmw_cyclonedds_cpp`** kết hợp đồng bộ thời gian **Chrony** (Pi 4 đồng bộ trực tiếp theo máy chủ ThinkPad `192.168.1.101`, độ lệch thực tế `RMS offset ~ 0.05 ms`).

---

## 2.2. Mô hình động học robot di động vi sai hai bánh

Robot TurtleBot3 Waffle sử dụng cấu trúc **dẫn động vi sai hai bánh chủ động độc lập** đặt đối xứng qua trục dọc thân xe, kết hợp bánh tự lựa (*caster wheel*) giữ thăng bằng. Các thông số hình học chuẩn của Waffle:
- Khoảng cách giữa tâm hai bánh chủ động: $L = 0.287\text{ m}$.
- Bán kính bánh xe chủ động: $r = 0.033\text{ m}$ (đường kính $66\text{ mm}$).

### 2.2.1. Động học thuận (Forward Kinematics)
Gọi $v_L, v_R\ (\text{m/s})$ lần lượt là vận tốc dài tiếp tuyến của bánh trái và bánh phải (tính từ vận tốc góc bánh xe $\omega_L, \omega_R$: $v_L = r\omega_L,\; v_R = r\omega_R$). Vận tốc dài $v$ theo trục dọc thân xe và vận tốc góc $\omega$ quanh trục thẳng đứng $Z$ được xác định bởi:

$$v = \frac{v_R + v_L}{2}, \qquad \omega = \frac{v_R - v_L}{L} \tag{2.1}$$

Trong hệ tọa độ toàn cục $(x, y, \theta)$ (với $\theta$ là góc hướng của đầu xe so với trục $+X$), phương trình vi phân chuyển động của tâm robot là:

$$\begin{bmatrix} \dot{x} \\ \dot{y} \\ \dot{\theta} \end{bmatrix} = \begin{bmatrix} \cos\theta & 0 \\ \sin\theta & 0 \\ 0 & 1 \end{bmatrix} \begin{bmatrix} v \\ \omega \end{bmatrix} \tag{2.2}$$

Từ (2.2), bộ ước lượng Odometry rời rạc theo chu kỳ lấy mẫu $\Delta t$ cập nhật vị trí robot như sau:

$$\begin{cases}
x_{k+1} = x_k + v_k \Delta t \cos\!\left(\theta_k + \dfrac{\omega_k \Delta t}{2}\right) \\
y_{k+1} = y_k + v_k \Delta t \sin\!\left(\theta_k + \dfrac{\omega_k \Delta t}{2}\right) \\
\theta_{k+1} = \theta_k + \omega_k \Delta t
\end{cases} \tag{2.3}$$

### 2.2.2. Động học nghịch (Inverse Kinematics)
Khi Nav2 hoặc bộ điều khiển AprilTag gửi lệnh vận tốc `/cmd_vel` gồm $(v, \omega)$, vận tốc yêu cầu cho từng bánh xe trái và phải được suy ra từ (2.1):

$$v_L = v - \frac{\omega L}{2}, \qquad v_R = v + \frac{\omega L}{2} \tag{2.4}$$

Phương trình (2.4) vừa được bo mạch OpenCR 1.0 sử dụng để cấp lệnh cho 2 động cơ Dynamixel XM430, vừa được ứng dụng trực tiếp trong giao diện **Cockpit HUD** của đề tài để hiển thị công suất tức thời của từng động cơ trái – phải.

> [!NOTE]
> **Ràng buộc phi holonomic (*Non-holonomic Constraint*):** Robot hai bánh vi sai có thành phần vận tốc ngang thân xe $v_y \equiv 0$, tức là **không thể trượt ngang sang trái hoặc phải**. Đây là cơ sở vật lý quan trọng giải thích vì sao thuật toán cập bến AprilTag trong Chương 4 phải thiết kế cơ chế **lùi lấy đà và nhập trục tâm 3 giai đoạn** thay vì chỉ xoay tại chỗ.

---

## 2.3. Hệ tọa độ và phép biến đổi không gian TF2

Thư viện **TF2** trong ROS 2 quản lý cây quan hệ hình học theo thời gian thực giữa toàn bộ các khung tọa độ trên robot và môi trường. Điểm $P_A = [x_A, y_A, z_A, 1]^T$ trong hệ tọa độ $A$ được chuyển sang hệ tọa độ $B$ qua ma trận biến đổi đồng nhất $4 \times 4$:

$$P_B = T_{B \leftarrow A} \cdot P_A = \begin{bmatrix} R_{3\times 3} & t_{3\times 1} \\ 0_{1\times 3} & 1 \end{bmatrix} P_A \tag{2.5}$$

Cây tọa độ chuẩn của hệ thống trong đề tài có cấu trúc phân cấp:

$$\texttt{map} \xrightarrow{\text{AMCL / SLAM}} \texttt{odom} \xrightarrow{\text{OpenCR (Encoder + IMU)}} \texttt{base\_footprint} \xrightarrow{\text{URDF tĩnh}} \begin{cases} \texttt{base\_scan} \\ \texttt{camera} \xrightarrow{\text{apriltag\_ros}} \texttt{tag36h11:ID} \end{cases}$$

- **`map → odom`:** Khử sai số trôi tích lũy (*drift*) của odometry nhờ khớp quét LiDAR lên bản đồ tĩnh.
- **Ứng dụng trong HMI:** Do `local_costmap` cập nhật trong hệ `odom` còn bản đồ `/map` nằm trong hệ `map`, phần mềm HMI (`amr_hmi_station.py`) đọc trực tiếp biến đổi `map → odom` ở tần số `10 Hz` để xoay và tịnh tiến lớp `local_costmap`, giúp vùng vật cản luôn khớp chính xác với tường bản đồ.

---

## 2.4. Cơ sở lý thuyết SLAM và lựa chọn thuật toán

### 2.4.1. So sánh các nhánh thuật toán SLAM 2D phổ biến

| Tiêu chí | EKF-SLAM | GMapping (FastSLAM) | **Graph-Based SLAM (`slam_toolbox`)** |
|---|---|---|---|
| Nguyên lý cốt lõi | Bộ lọc Kalman mở rộng | Bộ lọc hạt (*Particle Filter*) | Tối ưu đồ thị tư thế (*Pose Graph*) |
| Khả năng mở rộng bản đồ dài (hành lang) | Kém ($O(N^2)$ theo số mốc) | Trung bình (tốn RAM khi nhiều hạt) | **Rất tốt, tối ưu ma trận thưa** |
| Đóng vòng (*Loop Closure*) | Yếu | Hạn chế khi vòng lặp lớn | **Mạnh, tự chỉnh méo bản đồ khi khép vòng** |
| Lưu và tiếp tục cập nhật bản đồ (Serialize) | Không | Không | **Có (`/slam_toolbox/serialize_map`)** |
| Hỗ trợ chính thức trên ROS 2 Humble | Hạn chế | Không còn duy trì chính thức | **Gói chuẩn chính thức của ROS 2** |

Từ bảng so sánh, đề tài lựa chọn **Graph-Based SLAM** triển khai qua gói **`slam_toolbox`** ở chế độ trực tuyến bất đồng bộ (`online_async_launch.py`).

### 2.4.2. Tóm tắt bài toán tối ưu Graph-Based SLAM
Gọi $X = (x_1, x_2, \dots, x_T)^T$ là tập các nút biểu diễn tư thế robot theo thời gian, và $\mathcal{C}$ là tập các cạnh ràng buộc $(i, j)$ giữa hai nút với phép đo tương đối $z_{ij}$ và ma trận thông tin $\Omega_{ij}$. Sai lệch giữa phép đo thực tế và dự đoán từ tư thế hiện tại là $e_{ij}(x_i, x_j)$. Bài toán tìm cấu hình bản đồ tối ưu $X^*$ tương đương cực tiểu hóa hàm mục tiêu:

$$F(X) = \sum_{(i,j)\in\mathcal{C}} e_{ij}(x_i, x_j)^T \Omega_{ij} e_{ij}(x_i, x_j), \qquad X^* = \arg\min_X F(X) \tag{2.6}$$

Sử dụng khai triển Taylor bậc nhất $e_{ij}(X + \Delta X) \approx e_{ij}(X) + J_{ij}\Delta X$ và giải lặp **Gauss-Newton**, nghiệm hiệu chỉnh $\Delta X^*$ thỏa mãn hệ phương trình tuyến tính thưa:

$$H \Delta X^* = -b, \quad \text{với } H = \sum J_{ij}^T \Omega_{ij} J_{ij},\quad b = \sum J_{ij}^T \Omega_{ij} e_{ij} \tag{2.7}$$

Sau mỗi bước lặp, tư thế các nút được cập nhật $X \leftarrow X + \Delta X^*$ cho đến khi hội tụ, tạo ra bản đồ lưới chiếm chỗ 2D (*OccupancyGrid*) có độ nhất quán hình học cao.

---

## 2.5. Cơ sở lý thuyết điều hướng tự động Nav2

### 2.5.1. Định vị AMCL và cơ chế lọc vật cản động (`do_beamskip`)
Khi đã có bản đồ tĩnh, **AMCL (Adaptive Monte Carlo Localization)** sử dụng bộ lọc hạt KLD-sampling để ước lượng phân bố xác suất vị trí robot. Trong môi trường bệnh viện có người đi bộ cắt ngang LiDAR, đề tài kích hoạt mô hình xác suất `likelihood_field_prob` kết hợp **`do_beamskip: true`** để tự động loại bỏ các tia laser bị che khuất bất thường so với bản đồ tĩnh, giảm mạnh hiện tượng nhảy vị trí (*tracking jump*).

### 2.5.2. Bản đồ chi phí (Costmap) và hàm suy giảm Inflation
Nav2 sử dụng hai lớp bản đồ chi phí:
- **Global Costmap:** Phủ toàn bản đồ tĩnh để bộ lập kế hoạch toàn cục (*GridBased / NavFn*) tìm đường đi ngắn nhất từ điểm xuất phát đến đích.
- **Local Costmap:** Cửa sổ cục bộ xoay quanh robot, cập nhật liên tục theo LiDAR thực tế để tránh vật cản động và ghế inox.

Chi phí vùng đệm xung quanh vật cản giảm theo hàm mũ của khoảng cách $d$ tính từ biên vật cản (với bán kính nội tiếp $r_{\text{inscribed}}$ và hệ số suy giảm $k = \texttt{cost\_scaling\_factor}$):

$$C(d) = \exp\!\big(-k \cdot (d - r_{\text{inscribed}})\big) \times (\text{INSCRIBED\_COST} - 1) \tag{2.8}$$

Trong đề tài, hai lớp costmap được tách cấu hình rõ ràng: `global_costmap` dùng `inflation_radius: 0.20 m` và `cost_scaling_factor: 8.0` để robot **lọt qua cửa phòng hẹp**; `local_costmap` dùng `0.28 m` và `5.0` để **giữ khoảng cách an toàn khi né chân ghế inox**.

### 2.5.3. Lựa chọn bộ bám quỹ đạo: DWB so với Regulated Pure Pursuit (RPP)
| Tiêu chí | DWB Controller | **Regulated Pure Pursuit (RPP – Lựa chọn)** |
|---|---|---|
| Cách sinh lệnh `/cmd_vel` | Mô phỏng hàng trăm quỹ đạo mẫu $(v, \omega)$ mỗi chu kỳ | Tính bán kính cong hình học tới điểm nhìn trước (*lookahead point*) |
| Tải CPU trên Remote PC / SBC | Cao (dễ trễ chu kỳ `10 Hz` gây kẹt xoay tại chỗ) | **Rất nhẹ, ổn định thời gian thực** |
| Khả năng qua cửa hẹp và hành lang | Dễ lắc hoặc báo `Failed to make progress` | **Bám quỹ đạo mượt, tự giảm tốc khi vào cua gắt** |

---

## 2.6. Cơ sở lý thuyết thị giác máy tính và định vị 3D AprilTag

### 2.6.1. Mô hình camera lỗ kim và hiệu chuẩn camera
Phép chiếu một điểm 3D $(X_c, Y_c, Z_c)$ trong hệ tọa độ quang học camera lên ảnh 2D $(u, v)$ được mô tả bởi ma trận nội tham số $K$:

$$s \begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = K \begin{bmatrix} X_c \\ Y_c \\ Z_c \end{bmatrix}, \qquad K = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix} \tag{2.9}$$

Do ống kính webcam giá rẻ có méo xuyên tâm $(k_1, k_2, k_3)$ và méo tiếp tuyến $(p_1, p_2)$, camera bắt buộc phải được **hiệu chuẩn (Calibration)** bằng bảng bàn cờ (*Checkerboard 8×6*) trước khi đo khoảng cách 3D. Kết quả hiệu chuẩn thực tế trên `Microsoft LifeCam HD-3000` (`320×240`) của đề tài đạt sai số tái chiếu **`0.29 pixel`** với:
- $f_x = 342.72,\; f_y = 343.24,\; c_x = 167.39,\; c_y = 136.38$.
- Vector méo ống kính: $D = [0.2052,\; -0.7002,\; 0.0231,\; 0.0285,\; 0.0]$.

### 2.6.2. Trích xuất hình học 3D từ thẻ AprilTag (`tag36h11`)
Khi `apriltag_ros` phát hiện thẻ kích thước vật lý đã biết ($0.12\text{ m}$), thuật toán giải bài toán *Perspective-n-Point (PnP)* trả về vị trí tâm thẻ $(t_x, t_y, t_z)$ và quaternion quay $q = (q_x, q_y, q_z, q_w)$ trong hệ tọa độ quang học camera ($+X_c$ sang phải, $+Y_c$ hướng xuống, $+Z_c$ hướng thẳng phía trước ống kính).

Vì mặt phẳng thẻ luôn là mặt phẳng $XY$ cục bộ của thẻ, **vector pháp tuyến của mặt tường/thẻ** chính là cột thứ 3 (trục $Z_{\text{tag}}$) của ma trận quay $R(q)$. Chiếu lên mặt phẳng chuyển động ngang $(X_c, Z_c)$ và chuẩn hóa hướng ra ngoài phía robot ($n_z < 0$):

$$\vec{n} = \frac{(n_x, n_z)}{\sqrt{n_x^2 + n_z^2}}, \qquad n_x^{\text{raw}} = 2(q_x q_z + q_w q_y),\quad n_z^{\text{raw}} = 1 - 2(q_x^2 + q_y^2) \tag{2.10}$$

Từ $(t_x, t_z)$ và vector pháp tuyến đơn vị $\vec{n} = (n_x, n_z)$, đề tài tính **3 đại lượng bất biến hình học** so với mặt phẳng trạm tiếp nhận:
1. **Khoảng cách vuông góc từ camera tới mặt tường dán thẻ:**
   $$d_\perp = -(t_x n_x + t_z n_z) \tag{2.11}$$
2. **Độ lệch ngang của robot khỏi đường trục tâm vuông góc của thẻ** ($e_{\text{lat}} > 0$: robot lệch sang phải):
   $$e_{\text{lat}} = t_x n_z - t_z n_x \tag{2.12}$$
3. **Góc lệch song song giữa cản trước robot và mặt phẳng thẻ** ($\alpha = 0$: robot song song hoàn toàn với tường):
   $$\alpha = \operatorname{atan2}(-n_x, -n_z) \tag{2.13}$$

Các đại lượng (2.11)–(2.13) cho phép robot biết chính xác mình đang lệch ngang mấy centimet ngay cả khi đang quay mặt nhìn thẳng vào tâm thẻ ($t_x = 0$), khắc phục triệt để nhược điểm đi chéo góc của phương pháp chỉ bám tâm pixel 2D.

---

## 2.7. Lựa chọn phương án phần cứng và phần mềm

| Thành phần | Thiết bị / Công nghệ lựa chọn | Thông số chính | Lý do lựa chọn |
|---|---|---|---|
| **Khung xe & Truyền động** | TurtleBot3 Waffle + OpenCR 1.0 + 2× Dynamixel XM430 | $L = 0.287\text{ m}$, tải trọng ổn định, tích hợp IMU 9-DoF & Buzzer | Động cơ servo thông minh có encoder độ phân giải cao, PID nội chính xác, giảm sai số odometry (`< 1%`) |
| **Máy tính nhúng (Onboard)** | Raspberry Pi 4 Model B (4 GB RAM) | ARM Cortex-A72 64-bit, Ubuntu 22.04, ROS 2 Humble | Đủ năng lực truyền thông cảm biến thời gian thực và giám sát telemetry |
| **Cảm biến LiDAR 2D** | YDLIDAR G4C (Model 18) | Tầm đo `0.1–12 m`, `4 kHz`, `6.6 Hz`, `360°`, `115200 bps` | Tầm đo xa hơn RPLIDAR A1, hỗ trợ `resolution_fixed: true` ổn định cho `slam_toolbox` |
| **Camera nhận diện** | Microsoft LifeCam HD-3000 | USB 2.0, `320×240 @ 15 fps` (`YUYV`), hỗ trợ `v4l2-ctl` | Cho phép khóa phơi sáng thủ công (`exposure_time_absolute = 80`) chống nhòe chuyển động |
| **Hạ tầng mạng** | Router Wi-Fi 5 GHz ZTE H196A | Mạng nội bộ độc lập (PC cắm LAN, Pi 4 bắt 5 GHz) | Băng thông ổn định, không bị nghẽn bởi mạng công cộng |
| **Trạm điều khiển (Remote PC)** | ThinkPad L490 | Ubuntu 22.04, 16 GB RAM, ROS 2 Humble, PyQt5, SQLite | Đủ sức chạy đồng thời Nav2, AprilTag, HMI Cockpit và Rosbag không gây trễ robot |
| **Mở rộng chống kính (Đề xuất)** | 2× Cảm biến siêu âm HC-SR04 | Góc lắp `±30°`, qua cầu phân áp `1 kΩ / 2 kΩ` bảo vệ `3.3 V` | Bù điểm mù quang học của LiDAR 2D trước cửa kính trong suốt và bề mặt inox bóng |

---

## 2.8. Kết luận Chương 2

Chương 2 đã hệ thống hóa đầy đủ nền tảng lý thuyết toán học và kỹ thuật làm cơ sở cho đề tài: từ kiến trúc phân tán ROS 2 / CycloneDDS, động học robot vi sai Waffle, phép biến đổi TF2, tối ưu Graph-Based SLAM, điều hướng Nav2 (AMCL + Costmap + RPP) đến bài toán ước lượng hình học 3D AprilTag trong hệ tọa độ mặt tường. Chương 3 sẽ trình bày chi tiết thiết kế phần cứng, sơ đồ mạch điện và phương án cơ khí khay chứa vật tư y tế.
