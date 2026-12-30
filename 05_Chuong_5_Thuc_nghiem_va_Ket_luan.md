# CHƯƠNG 5. KIỂM NGHIỆM, ĐÁNH GIÁ KẾT QUẢ VÀ HƯỚNG PHÁT TRIỂN

## 5.1. Kịch bản và môi trường kiểm nghiệm

Hệ thống được kiểm nghiệm trực tiếp trên phần cứng thật (**TurtleBot3 Waffle + YDLIDAR G4C + Raspberry Pi 4B + Microsoft LifeCam HD-3000 + ThinkPad L490**) kết nối qua mạng nội bộ Wi-Fi 5 GHz (`ZTE H196A`), trong không gian phòng làm việc và hành lang mô phỏng môi trường khoa phòng bệnh viện (có cửa ra vào hẹp, ghế chân inox sáng bóng và người di chuyển cắt ngang).

---

## 5.2. Kết quả kiểm nghiệm đã hoàn thành trên phần cứng thật

### 5.2.1. Kiểm nghiệm hạ tầng truyền thông, cảm biến và Odometry

**Bảng 5.1: Kết quả kiểm chuẩn phần cứng, cảm biến và truyền thông (đã đo thực tế)**

| Hạng mục kiểm nghiệm | Phương pháp đo | Kết quả thực tế | Đánh giá |
|---|---|---|---|
| **Đồng bộ thời gian (Chrony)** | `chronyc tracking` trên Pi 4 theo `192.168.1.101` | `RMS offset ≈ 0.05 ms` | Đạt chuẩn (`< 1 ms`), không rớt gói TF |
| **Tần số quét LiDAR G4C** | `ros2 topic hz /scan_filtered` (`106` mẫu) | `6.59 – 6.67 Hz`, `std dev ≈ 0.005 s`, `614 điểm/vòng` | Ổn định, hết lỗi lệch số tia của `slam_toolbox` |
| **Độ chính xác Odometry (đi thẳng 1 m)** | Đo thước thực tế vs `/odom` | Thực tế `99.5 cm` / Odom `1.004 m` (sai số `< 1%`) | Rất chính xác, đủ chuẩn cho SLAM/AMCL |
| **Độ chính xác Odometry + IMU (xoay 360°)** | Đánh dấu vị trí tâm trên sàn và xoay tròn 1 vòng | Sai số vị trí `1 – 2 mm`, góc khép kín chuẩn | IMU OpenCR hoạt động ổn định |
| **Hiệu chuẩn Camera (`320×240 YUYV`)** | Bảng bàn cờ `8×6` (`camera_calibration`) | Sai số tái chiếu **`0.29 pixel`** | Đạt yêu cầu đo khoảng cách 3D |
| **Nhận diện AprilTag (`tag36h11`, `120 mm`)** | Dán các thẻ `ID 4, 5, 6` & khóa `exposure = 80` | `decision_margin ≈ 161`, không nhòe khi xoay nhẹ | Ổn định cho cập bến 3 giai đoạn |

---

## 5.3. Các hạng mục thực nghiệm định lượng cần bổ sung hoàn thiện

> [!WARNING]
> **[CHƯA HOÀN THÀNH — CẦN CHẠY THỰC NGHIỆM TRÊN XE VÀ ĐIỀN SỐ LIỆU THẬT]**  
> Các bảng 5.2, 5.3, 5.4 và 5.5 dưới đây đã được dựng sẵn theo đúng cấu trúc công cụ trong phần mềm `amr_hmi_station.py`. Bạn hãy chạy từng kịch bản trên hành lang thật rồi điền số liệu đo được vào các ô `[...]` và chèn ảnh chụp tương ứng.

### 5.3.1. Thực nghiệm lập bản đồ và đánh giá hiệu quả lọc nhiễu

- **Bản đồ đã quét thử nghiệm:** `tang1_v3.pgm` (`316 × 90 pixel`, độ phân giải `0.05 m/pixel`, tương đương vùng khảo sát `15.8 m × 4.5 m`).
- **Cách lấy số liệu:** Mở tab **`Benchmark`** trên `amr_hmi_station.py` → chọn `~/maps/tang1_v3.pgm` → bấm **`Analyze & Clean Map`** để lấy báo cáo số cụm nhiễu trước/sau lọc.

**Bảng 5.2: Đánh giá định lượng hiệu quả lọc nhiễu bản đồ (Raw SLAM vs Filtered + OpenCV Clean)**

| Chỉ tiêu đánh giá | Bản đồ gốc (`map_raw`) | Bản đồ sau lọc (`map_clean`) | Mức cải thiện (%) |
|---|---|---|---|
| Tổng số cụm điểm đen (*clusters*) | `[...]` | `[...]` | `[...]` % |
| Số cụm nhiễu rời (`≤ 4 px`) | `[...]` | `0` | `[...]` % |
| Tổng số ô bị chiếm chỗ (*occupied cells*) | `[...]` | `[...]` | `[...]` % |

> [!WARNING]
> **[CHƯA HOÀN THÀNH — CHÈN ẢNH]**  
> - Chèn **Hình 5.1:** So sánh trực quan bản đồ `tang1_v3.pgm` (trước lọc) và `tang1_v3_clean.pgm` (sau lọc OpenCV & chỉnh cửa thông).

---

### 5.3.2. Thực nghiệm độ ổn định định vị khi có người đi bộ cắt ngang

- **Cách lấy số liệu:** Bật **`Start Jump Monitor`** tại tab **`Benchmark`** (ngưỡng nhảy `≥ 0.10 m` hoặc `≥ 10°`), cho người đi bộ cắt ngang trước LiDAR 5 lần trong lúc robot chạy tuyến cố định.

**Bảng 5.3: So sánh độ ổn định định vị `map → odom` khi có vật cản động**

| Cấu hình AMCL | Số lần nhảy TF (*Tracking Jumps*) | Độ nhảy vị trí lớn nhất (m) | Độ nhảy góc lớn nhất (°) |
|---|---|---|---|
| Không bật `do_beamskip` | `[...]` | `[...]` | `[...]` |
| Có bật `do_beamskip: true` + `likelihood_field_prob` | `[...]` | `[...]` | `[...]` |

---

### 5.3.3. Thực nghiệm độ chính xác dừng đỗ: Nav2 thuần so với Nav2 + AprilTag 3D

- **Cách lấy số liệu:** Chọn trạm `ID 6` (`Dist = 0.40 m`), cho robot xuất phát từ vị trí lệch góc `15°–30°` và lệch ngang `15–25 cm`, lặp lại **5 lần** cho mỗi phương pháp và đo sai số thực tế bằng thước dây + thước đo góc so với vạch chuẩn dán trên sàn.

**Bảng 5.4: So sánh sai số dừng đỗ thực tế (5 lần đo lặp)**

| Lần đo | Nav2 thuần — Sai số khoảng cách (cm) | Nav2 thuần — Lệch góc (°) | Nav2 + AprilTag 3D — Sai số khoảng cách (cm) | Nav2 + AprilTag 3D — Lệch ngang (cm) | Nav2 + AprilTag 3D — Lệch góc song song (°) |
|---|---|---|---|---|---|
| Lần 1 | `[...]` | `[...]` | `[...]` | `[...]` | `[...]` |
| Lần 2 | `[...]` | `[...]` | `[...]` | `[...]` | `[...]` |
| Lần 3 | `[...]` | `[...]` | `[...]` | `[...]` | `[...]` |
| Lần 4 | `[...]` | `[...]` | `[...]` | `[...]` | `[...]` |
| Lần 5 | `[...]` | `[...]` | `[...]` | `[...]` | `[...]` |
| **Trung bình** | **`[...]`** | **`[...]`** | **`[...]`** | **`[...]`** | **`[...]`** |
| **Lớn nhất (Max)** | **`[...]`** | **`[...]`** | **`[...]`** | **`[...]`** | **`[...]`** |

> [!WARNING]
> **[CHƯA HOÀN THÀNH — CHÈN ẢNH]**  
> - Chèn **Hình 5.2:** Ảnh chụp thực tế robot tự động căn chỉnh song song trước mặt thẻ AprilTag `ID 6` và kết quả log sai số trên `amr_hmi_station.py`.

---

### 5.3.4. Thực nghiệm hiệu năng bộ điều khiển (DWB vs RPP) và kịch bản vận hành tổng thể

- **Cách lấy số liệu:** Ghi bằng tab **`Performance`** (`Export CSV`) trên cùng một lộ trình có cửa hẹp và ghế inox chắn ngang; kiểm thử thêm toàn chu trình **Tạo đơn USER → `Undock` → Né ghế inox → Căn chỉnh AprilTag → Phát còi → Quay về `ID 0`** và kiểm thử Failsafe pin yếu `≤ 11.1 V`.

**Bảng 5.5: So sánh hiệu năng bộ điều khiển bám quỹ đạo (DWB vs RPP)**

| Chỉ tiêu | DWB Controller | Regulated Pure Pursuit (RPP) |
|---|---|---|
| Tải CPU trung bình trên Remote PC (%) | `[...]` | `[...]` |
| Mức chiếm dụng RAM (MB) | `[...]` | `[...]` |
| Thời gian hoàn thành lộ trình (s) | `[...]` | `[...]` |
| Khả năng qua cửa hẹp & né ghế inox | `[Đạt / Kẹt]` | `[Đạt / Mượt]` |

> [!WARNING]
> **[CHƯA HOÀN THÀNH — CHÈN BIỂU ĐỒ & ẢNH KỊCH BẢN END-TO-END]**  
> - Chèn **Hình 5.3:** Biểu đồ CPU / RAM / Tần số `/scan_filtered` xuất từ tab `Performance` / `Rosbag Suite`.  
> - Chèn **Hình 5.4:** Chuỗi 4 ảnh chụp robot hoàn thiện khay hàng thực hiện giao nhận 1 đơn hàng y tế hoàn chỉnh (Xuất phát `ID 0` → Né ghế inox → Dừng vuông góc tại phòng đích → Quay về `ID 0`).

---

## KẾT LUẬN CHUNG VÀ HƯỚNG PHÁT TRIỂN

### 1. Kết quả đạt được
Đề tài đã hoàn thành mục tiêu thiết kế và xây dựng hệ thống **Robot tự hành vận chuyển vật tư y tế trên nền tảng ROS 2 Humble** với các kết quả chính:
- Xây dựng thành công hạ tầng phần cứng và truyền thông thời gian thực ổn định trên **TurtleBot3 Waffle + YDLIDAR G4C + Raspberry Pi 4B + OpenCR 1.0 + Camera USB** qua Wi-Fi 5 GHz (`CycloneDDS`, `Chrony < 0.1 ms`), đạt sai số odometry `< 1%` và sai số hiệu chuẩn camera `0.29 pixel`.
- Giải quyết triệt để các vấn đề thực tế: tách 2 chuỗi `laser_filters` cho SLAM và Nav2 để phát hiện chân ghế inox, chuyển sang bộ bám đường **Regulated Pure Pursuit**, khóa phơi sáng thủ công camera triệt tiêu nhòe ảnh khi xoay và tự động biến đổi TF `map ← odom` giúp `local_costmap` khớp tường trên giao diện.
- Phát triển thuật toán **cập bến chính xác hai lớp (Nav2 + AprilTag 3D 3 giai đoạn)** tích hợp khóa an toàn LiDAR chính diện, cơ chế `Undock` khi rời trạm và cơ chế Failsafe tự hủy đơn về trạm gốc `ID 0` khi pin `≤ 11.1 V`.
- Xây dựng hoàn chỉnh phần mềm **Trạm điều khiển HMI (`amr_hmi_station.py`)** kết hợp **SQLite Database** phân quyền rõ ràng giữa `DEV` (8 tab kỹ thuật, Cockpit HUD, Rosbag, Benchmark) và `USER` (giao diện điều phối thuốc/máu/tài liệu dành cho nhân viên y tế).

### 2. Hạn chế còn tồn tại
- Hệ thống mới vận hành trong phạm vi một mặt sàn phẳng (chưa tích hợp giao tiếp gọi thang máy di chuyển liên tầng).
- Cảm biến LiDAR 2D vẫn có hạn chế vật lý với cửa kính trong suốt và vật cản nằm ngoài mặt phẳng quét laser (cần hoàn thiện thi công thực tế nhánh 2 cảm biến siêu âm `HC-SR04` đã thiết kế ở Chương 3).
- Chưa trang bị tiếp điểm sạc tự động vật lý tại trạm gốc `ID 0`.

### 3. Hướng phát triển
- Hoàn thiện lắp đặt 2 cảm biến siêu âm `HC-SR04` (hoặc nâng cấp camera độ sâu `Intel RealSense D435`) để phát hiện vật cản 3D và cửa kính trong suốt.
- Bổ sung trạm sạc tiếp điểm tự động tại `ID 0` kết hợp khay dẫn hướng chữ U và cảm biến xác nhận nhận hàng trên khay cùng màn hình cảm ứng `3.5 inch` trên thân xe.
- Mở rộng điều phối đa robot (*Multi-Robot Fleet Management*) và tích hợp với phần mềm quản lý bệnh viện (HIS).

---

## TÀI LIỆU THAM KHẢO

[1] S. Macenski, T. Foote, B. Gerkey, C. Lalancette, and W. Woodall, *"Robot Operating System 2: Design, architecture, and uses in the wild,"* Science Robotics, vol. 7, no. 66, 2022.  
[2] S. Macenski and I. Jambrecic, *"SLAM Toolbox: SLAM for the dynamic world,"* Journal of Open Source Software, vol. 6, no. 61, p. 2783, 2021.  
[3] S. Macenski, F. Martín, R. White, and J. Ginés Clavero, *"The Marathon 2: A Navigation System,"* IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS), 2020.  
[4] G. Grisetti, R. Kümmerle, C. Stachniss, and W. Burgard, *"A Tutorial on Graph-Based SLAM,"* IEEE Intelligent Transportation Systems Magazine, vol. 2, no. 4, pp. 31–43, 2010.  
[5] J. Wang and E. Olson, *"AprilTag 2: Efficient and robust fiducial detection,"* IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS), pp. 4193–4198, 2016.  
[6] C. Cadena et al., *"Past, Present, and Future of Simultaneous Localization and Mapping: Toward the Robust-Perception Age,"* IEEE Transactions on Robotics, vol. 32, no. 6, pp. 1309–1332, 2016.  
[7] ROBOTIS Co., Ltd., *"TurtleBot3 e-Manual (Waffle & OpenCR 1.0),"* [Online]. Available: https://emanual.robotis.com/docs/en/platform/turtlebot3/overview/  
[8] Open Navigation LLC, *"Nav2 Documentation (ROS 2 Humble),"* [Online]. Available: https://docs.nav2.org/  
[9] Automatic Addison, *"ROS 2 Navigation Tuning Guide (Nav2),"* [Online]. Available: https://automaticaddison.com/ros-2-navigation-tuning-guide-nav2/  
[10] Eclipse Foundation, *"Eclipse Cyclone DDS Documentation,"* [Online]. Available: https://cyclonedds.io/

---

## PHỤ LỤC: HƯỚNG DẪN CÀI ĐẶT VÀ VẬN HÀNH NHANH HỆ THỐNG

### A.1. Khởi động trên Raspberry Pi 4 (`192.168.1.100`)
```bash
# Cấp quyền thực thi (1 lần duy nhất)
sed -i 's/\r$//' ~/tb3_config/amr_robot_bringup.sh ~/tb3_config/amr_telemetry_node.py
chmod +x ~/tb3_config/amr_robot_bringup.sh

# Khởi động đồng bộ OpenCR + YDLIDAR G4C + Telemetry + Camera (manual exposure)
~/tb3_config/amr_robot_bringup.sh
```

### A.2. Khởi động Trạm điều khiển HMI trên Remote PC (`192.168.1.101`)
```bash
# Cài thư viện phụ thuộc (1 lần duy nhất)
sudo apt install -y python3-pyqt5 python3-matplotlib python3-psutil \
  python3-opencv python3-numpy ros-humble-rosbag2-py ros-humble-rosbag2-storage-mcap

# Khởi chạy phần mềm Hospital AMR Control Station
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
python3 ~/tb3_config/medibot_studio/amr_hmi_station.py
```

### A.3. Tài khoản mặc định & Quy trình triển khai địa điểm mới
- Tài khoản kỹ sư (`DEV`): `dev` / `123456` — Tài khoản vận hành (`USER`): `user` / `123456`.
- Triển khai tại địa điểm mới với $N$ phòng: dán thẻ `tag36h11` (`ID 0` tại trạm gốc, `ID 1..N` tại các phòng) → đặt robot đối diện `ID 0` → `Start SLAM` → `Save Map` → lọc nhiễu tại tab `Benchmark` → `Start Nav2` → lái tới từng phòng, bấm `Align to Tag` và `Capture Current Robot Pose` trong tab `Database` → chuyển sang tài khoản `USER` để vận hành giao nhận tự động.
