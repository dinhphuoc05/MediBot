# CHƯƠNG 4. XÂY DỰNG PHẦN MỀM ROS 2, THUẬT TOÁN APRILTAG VÀ GIAO DIỆN HMI

## 4.1. Kiến trúc phần mềm phân tán và chuẩn hóa các mô-đun

Toàn bộ phần mềm hệ thống được tổ chức thành các mô-đun độc lập, tách bạch rõ giữa **tầng thu thập trên robot (Raspberry Pi 4)** và **tầng xử lý, điều phối, giao diện trên trạm điều khiển (ThinkPad)**:

| Tên mô-đun | Nơi chạy | Chức năng chính |
|---|---|---|
| `robot_g4c.launch.py` & `ydlidar_g4c.yaml` | Pi 4 | Khởi chạy OpenCR 1.0, `robot_state_publisher` và driver `ydlidar_ros2_driver` cho G4C |
| `amr_telemetry_node.py` | Pi 4 | Thu thập CPU%, RAM, Disk, Nhiệt độ °C, trạng thái nguồn (`vcgencmd`) và Wi-Fi dBm phát lên `/amr/system_telemetry` |
| `amr_robot_bringup.sh` | Pi 4 | Script khởi động đồng bộ 1 lệnh (Robot + Telemetry + Camera `320×240` + khóa phơi sáng `v4l2-ctl`) |
| `laser_filter_g4c.yaml` & `laser_filter_nav_g4c.yaml` | Remote PC | Hai chuỗi lọc LiDAR tách biệt cho SLAM (lọc sạch nhiễu hạt) và Nav2 (giữ tia mảnh bắt chân ghế inox) |
| `slam_g4c.yaml` & `nav2_waffle_g4c.yaml` | Remote PC | Cấu hình `slam_toolbox` và Nav2 (`AMCL + do_beamskip + Costmap + RPP`) |
| `apriltag_g4c.yaml` | Remote PC | Cấu hình `apriltag_ros` giải mã họ `tag36h11` (`size: 0.12 m`, `decimate: 1.0`) |
| `amr_ros2_controller.py` | Remote PC | Node ROS 2 hợp nhất: điều hướng đơn/đa điểm, biến đổi TF `map ← odom`, căn chỉnh AprilTag 3 giai đoạn, `Undock`, khóa LiDAR cận, Failsafe pin yếu, Rosbag & Performance |
| `amr_database.py` | Remote PC | Lớp cơ sở dữ liệu SQLite (`users`, `stations`, `cargo_catalog`, `orders`) có băm mật khẩu SHA-256 + muối (*salt*) |
| `amr_hud_widgets.py` | Remote PC | Các widget đồ họa buồng lái công nghiệp (đồng hồ 2 động cơ, la bàn số, nút Safety Interlock) |
| `amr_hmi_station.py` | Remote PC | Ứng dụng HMI PyQt5 hoàn chỉnh hỗ trợ đăng nhập phân quyền `DEV` (8 tab) và `USER` (2 tab) |

---

## 4.2. Triển khai tầng Onboard trên Raspberry Pi 4

### 4.2.1. Hiệu chỉnh driver YDLIDAR G4C và OpenCR 1.0
Qua thử nghiệm thực tế trên phần cứng thật, đề tài đã xử lý các vấn đề kỹ thuật đặc thù:
- **Cố định cổng thiết bị (`udev rule`):** Gắn bí danh `/dev/ydlidar` cho bộ chuyển USB-UART của G4C để không bị đổi tên `/dev/ttyUSB0`/`ttyUSB1` sau mỗi lần khởi động lại.
- **Sửa lỗi ngược trái – phải và lệch số tia quét:** Trong `ydlidar_g4c.yaml`, thiết lập `inverted: true` (khắc phục bản đồ bị soi gương), `resolution_fixed: true` (ổn định số tia quét cố định `~614 điểm/vòng` ở tần số `~6.6 Hz`, chấm dứt lỗi treo `slam_toolbox` do sai lệch số lượng tia).
- **Đồng bộ kiểu thông điệp vận tốc:** Cấu hình `enable_stamped_cmd_vel: false` trên cả `robot_g4c.launch.py` và `nav2_waffle_g4c.yaml` để khớp chuẩn `geometry_msgs/msg/Twist` của ROS 2 Humble.

### 4.2.2. Xử lý nhòe chuyển động (*Motion Blur*) trên Camera USB
Khi chạy `v4l2_camera_node` (`320×240 YUYV @ 15 fps`) ở chế độ phơi sáng tự động trong phòng, tốc độ màn trập chậm làm mất dấu nhận diện AprilTag ngay khi robot xoay nhẹ. Đề tài tích hợp tự động lệnh `v4l2-ctl` vào `amr_robot_bringup.sh`:
- Tắt tự động phơi sáng (`auto_exposure=1`), giảm thời gian phơi sáng xuống **`8 ms`** (`exposure_time_absolute=80`), bù sáng/tương phản (`brightness=160`, `contrast=7`) và đặt tần số lưới điện **`50 Hz`** (`power_line_frequency=1`). Kết quả ảnh thẻ sắc nét, giữ được nhận diện ổn định ngay cả trong lúc robot quay đầu.

---

## 4.3. Cấu hình chuỗi lọc LiDAR, SLAM Toolbox và Nav2

### 4.3.1. Chiến lược tách riêng bộ lọc cho SLAM và Nav2
| Bộ lọc trong chuỗi | `laser_filter_g4c.yaml` (Chế độ SLAM) | `laser_filter_nav_g4c.yaml` (Chế độ Nav2) | Mục đích kỹ thuật |
|---|---|---|---|
| `LaserScanRangeFilter` | `0.12 – 11.5 m` | `0.12 – 11.5 m` | Loại điểm chạm khung xe và nhiễu vượt tầm đo G4C |
| `ScanShadowsFilter` | Bật | Bật | Xóa tia bóng giả tại mép tường/góc cửa |
| `LaserScanSpeckleFilter` | **Bật** | **Tắt** | SLAM cần bản đồ sạch không chấm rác; Nav2 phải **giữ lại 1–2 tia phản xạ mảnh từ chân ghế inox** để không đâm vào ghế |

### 4.3.2. Các tham số tinh chỉnh trọng yếu của Nav2 (`nav2_waffle_g4c.yaml`)
- **AMCL:** Sử dụng `likelihood_field_prob`, `do_beamskip: true`, `update_min_d: 0.05`, `update_min_a: 0.05`, `max_beams: 120`, `alpha1..alpha4: 0.08` — bám sát thực tế độ chính xác cao của odometry Waffle và chống nhiễu người đi bộ.
- **Tách Inflation Costmap:** `global_costmap` (`inflation_radius: 0.20`, `cost_scaling_factor: 8.0`) giúp tạo đường xuyên qua cửa phòng hẹp; `local_costmap` (`0.28`, `5.0`) bảo đảm né ghế inox an toàn.
- **Bộ bám đường & Dung sai đích:** Chuyển từ `DWB` sang **`RegulatedPurePursuitController`**, đặt `expected_planner_frequency: 3.0 Hz`, `xy_goal_tolerance: 0.08 m`, `yaw_goal_tolerance: 0.10 rad`.

---

## 4.4. Thuật toán điều phối giao nhận, AprilTag 3D 3 giai đoạn và an toàn đa lớp

### 4.4.1. Luồng dữ liệu ROS 2 và cây hệ tọa độ `tf2`
```mermaid
flowchart LR
    subgraph ON["Dữ liệu từ Pi 4"]
        S1["/scan (6.6 Hz, BEST_EFFORT)"]
        S2["/odom & /imu (30 Hz)"]
        S3["/image_raw (320x240, 15 fps)"]
        S4["/battery_state & /amr/system_telemetry"]
    end

    subgraph PC["Xử lý trên Remote PC"]
        F1["laser_filters\n(/scan_filtered)"]
        A1["apriltag_node\n(/detections)"]
        AM["AMCL / slam_toolbox\n(TF: map -> odom)"]
        NV["Nav2 Planner + RPP\n(/global_costmap, /local_costmap, /plan)"]
        HM["amr_ros2_controller.py\n+ amr_hmi_station.py"]
    end

    S1 --> F1 --> AM
    F1 --> NV
    S2 --> AM
    S3 --> A1 --> HM
    S4 --> HM
    AM --> NV
    NV <--> HM
    HM -->|"/cmd_vel (Twist)"| ACT["OpenCR -> Dynamixel"]
```

### 4.4.2. Thuật toán căn chỉnh AprilTag 3D 3 giai đoạn + Khóa LiDAR cận
Do robot hai bánh có ràng buộc phi holonomic (không trượt ngang được), đề tài xây dựng thuật toán căn chỉnh 3 giai đoạn dựa trên các đại lượng hình học $(d_\perp, e_{\text{lat}}, \alpha)$ từ Chương 2:

```mermaid
flowchart TD
    D0(["Bắt đầu dock_apriltag_sync(tag_id, target_dist)"]) --> D1["Tra cứu TF (camera -> tag36h11:ID)\nKiểm tra tuổi TF <= 1.0 s"]
    D1 --> D2{"Có TF hợp lệ?"}
    D2 -- "Không" --> DW["Dừng tạm (0, 0), chờ khung hình mới\n(Timeout 35 s)"] --> D1
    D2 -- "Có" --> D3["Lọc thông thấp (EMA 0.35) pháp tuyến (nx, nz)\nTính d_perp, lat_err, wall_ang, tag_bearing"]

    D3 --> S1{"GIAI ĐOẠN 1 - Quá sát tường & lệch ngang?\n|lat_err| > 4.5 cm VÀ d_perp < target_dist + 12 cm"}
    S1 -- "Có" --> BACK["Lùi lấy đà (v = -0.055 m/s) giữ thẻ giữa ảnh\ncho đến khi d_perp >= 0.68 m"] --> D1
    S1 -- "Không" --> S3{"GIAI ĐOẠN 3 - Đã vào vùng khóa song song?\n|d_perp - target_dist| <= 2 cm VÀ |lat_err| <= 4 cm"}

    S3 -- "Chưa (GIAI ĐOẠN 2)" --> S2["Nhập trục tâm vuông góc:\n• Khóa góc nhìn thẻ trong +-12.6° (không văng FOV)\n• Giảm 60% vận tốc thẳng khi đang cua gắt"]
    S2 --> LG{"Khóa cứng LiDAR chính diện:\nv_x > 0 VÀ front_lidar_dist <= max(0.15, target_dist-0.12)?"}
    LG -- "Có" --> CL["Ép v_x = 0.0 (Chống đâm tường)"] --> PUB
    LG -- "Không" --> PUB["Xuất /cmd_vel (v_x, w_z)"] --> D1

    S3 -- "Đạt (GIAI ĐOẠN 3)" --> AL{"|tx| <= 1.5 cm VÀ |wall_ang| <= 3.5°?"}
    AL -- "Chưa" --> ROT["v_x = 0.0, xoay tinh chỉnh tại chỗ"] --> D1
    AL -- "Ổn định 3 chu kỳ" --> OK(["Dừng (0, 0), phát còi OpenCR\nHoàn tất căn chỉnh song song"])
```

### 4.4.3. Cơ chế `Undock` và Bảo vệ pin yếu tự động về trạm gốc (`ID 0`)
- **`Undock` trước khi xuất phát (`undock_before_depart`):** Trước khi gọi Nav2 rời trạm, nếu tia LiDAR chính diện phát hiện vật cản/tường `< 0.65 m` và phía sau thoáng `> 0.35 m`, robot tự động lùi thẳng `0.25 m` (`v = -0.08 m/s`) để thoát khỏi vùng sát tường hoặc khay chữ U.
- **Bảo vệ pin yếu (*Low-Battery Failsafe*):** Nếu `/battery_state` duy trì `≤ 11.1 V` trong 10 chu kỳ liên tiếp khi robot đang làm nhiệm vụ ngoài hành lang, hệ thống tự hủy tác vụ Nav2/Docking hiện tại, ghi trạng thái đơn `Huy do pin yeu` vào SQLite, phát còi cảnh báo `Tone 2` và tự động dẫn robot quay về trạm gốc `ID 0`.

---

## 4.5. Thiết kế Cơ sở dữ liệu SQLite và Trạm điều khiển HMI (`DEV` / `USER`)

### 4.5.1. Cấu trúc Cơ sở dữ liệu quan hệ (`amr_database.py`)
Cơ sở dữ liệu lưu cục bộ tại `~/tb3_config/amr_hospital.db` gồm 4 bảng:
1. **`users`:** Quản lý tài khoản đăng nhập phân quyền `DEV` (kỹ sư) và `USER` (nhân viên y tế), mật khẩu băm `SHA-256` kèm muối ngẫu nhiên.
2. **`stations`:** Ánh xạ từng phòng bệnh/trạm tiếp nhận theo khóa chính `tag_id` (`0` = Trạm gốc `HOME`, `1..N` = các phòng), lưu tọa độ `(x_m, y_m, yaw_deg)` và khoảng cách dừng `dock_dist_m`. Tài khoản `DEV` chỉ cần lái xe vào đúng vị trí hoặc bấm `Align to Tag` rồi nhấn **`Capture Current Robot Pose`** để lưu nhanh vào bảng.
3. **`cargo_catalog`:** Quản lý danh mục vật tư y tế theo nhóm (*Thuốc*, *Máu & Chế phẩm*, *Tài liệu*, *Vật tư y tế*), tên cụ thể, mô tả chi tiết (liều lượng, nhóm máu `O+/A+/B+/AB-`), đơn vị tính, mức độ ưu tiên và ghi chú bảo quản.
4. **`orders`:** Tự động lưu nhật ký toàn bộ đơn giao nhận kèm thời điểm tạo, thời điểm hoàn thành, trạng thái thực thi và hỗ trợ xuất file `.csv`.

### 4.5.2. Các phân hệ chức năng trên giao diện `amr_hmi_station.py`
- **Tài khoản `USER` (2 tab vận hành gọn nhẹ):**
  1. **`Cockpit`:** Giao diện buồng lái trực quan gồm 2 đồng hồ vòng cung công suất động cơ Trái/Phải (tính từ động học vi sai Waffle $L = 0.287\text{ m}$), khung HUD `MAP | COMPASS | MAIN` kèm la bàn số, thanh điều chỉnh tốc độ, nút `RETURN HOME (ID 0)` và nút `SAFETY / E-STOP`.
  2. **`Dispatch`:** Giao diện đặt lệnh giao hàng y tế — chọn loại hàng → chọn mặt hàng (tự hiển thị chi tiết bảo quản) → chọn số lượng → chọn phòng đích theo `Tag ID` → bấm **`GUI LENH GIAO HANG`**.
- **Tài khoản `DEV` (đầy đủ 8 tab kỹ thuật):** Bổ sung thêm **`Map & Control`** (hiển thị `/map`, biến đổi `local_costmap` khớp tường qua TF `map ← odom`, thao tác kéo mũi tên đặt `Nav Goal`, `Add WP`, `2D Pose`, hỗ trợ cả `Nav Through Poses` và `Waypoint Following`, lái tay `W/A/S/D` thả dừng, chọn 5 kiểu còi OpenCR), **`Database`**, **`Performance`** (biểu đồ CPU/RAM/Hz sửa lỗi QoS `BEST_EFFORT`), **`Dashboard`** (giám sát đồng thời ThinkPad và Pi 4), **`Rosbag`** (ghi/phát/chuyển CSV) và **`Benchmark`** (lọc nhiễu bản đồ OpenCV & bộ đếm nhảy TF).

> [!WARNING]
> **[CHƯA HOÀN THÀNH — CHỤP ẢNH GIAO DIỆN HMI MỚI NHẤT]**  
> - Sau khi chạy `amr_hmi_station.py` trên ThinkPad, chụp và chèn:  
>   1. **Hình 4.1:** Giao diện tab `Cockpit` (đồng hồ động cơ + la bàn số + nút Safety).  
>   2. **Hình 4.2:** Giao diện tab `Map & Control` và `Dispatch` (đặt đơn giao hàng từ Database).  
>   3. **Hình 4.3:** Giao diện tab `Database` (bảng danh sách phòng theo `Tag ID` và danh mục vật tư y tế).

---

## 4.6. Kết luận Chương 4

Chương 4 đã trình bày đầy đủ quá trình xây dựng và tích hợp phần mềm cho toàn bộ hệ thống AMR y tế: từ tối ưu tầng phần cứng trên Pi 4, tách bộ lọc LiDAR thực chiến, triển khai thuật toán cập bến AprilTag 3D 3 giai đoạn kèm khóa LiDAR và bảo vệ pin yếu, cho tới hoàn thiện phần mềm Trạm điều khiển HMI tích hợp SQLite phân quyền `DEV`/`USER`. Chương 5 sẽ trình bày các kết quả kiểm nghiệm, bảng số liệu thực nghiệm và đánh giá tổng thể hệ thống.
