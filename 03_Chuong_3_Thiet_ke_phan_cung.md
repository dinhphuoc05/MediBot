# CHƯƠNG 3. THIẾT KẾ PHẦN CỨNG, SƠ ĐỒ MẠCH ĐIỆN VÀ CƠ KHÍ

## 3.1. Kiến trúc tổng thể phần cứng và sơ đồ khối hệ thống

Hệ thống được thiết kế theo mô hình **phân tán 2 tầng** nhằm tối ưu độ tin cậy thời gian thực trên robot nhưng vẫn tận dụng tối đa năng lực tính toán và lưu trữ trên trạm điều khiển trung tâm:
- **Tầng trên robot (Onboard):** Gồm khối nguồn LiPo + bảo vệ cứng, bo mạch điều khiển động lực OpenCR 1.0 + 2 động cơ Dynamixel XM430, máy tính nhúng Raspberry Pi 4B, cảm biến YDLIDAR G4C và camera USB.
- **Tầng trạm điều khiển trung tâm (Remote PC):** Máy tính ThinkPad L490 kết nối qua mạng nội bộ Wi-Fi 5 GHz (ZTE H196A), thực thi các tác vụ tính toán nặng gồm lọc LiDAR, SLAM, Nav2, giải mã AprilTag 3D, cơ sở dữ liệu SQLite và giao diện HMI.

```mermaid
flowchart TB
    subgraph L1["TẦNG 1: NGUỒN & AN TOÀN CỨNG"]
        BAT["Pin LiPo 3S (11.1 - 12.6V)"]
        FUSE["Cầu chì 10A + Công tắc tổng"]
        ESTOP["Nút E-STOP cứng (NC)"]
        BUCK["Mạch hạ áp Buck 5V / 5A\n(Tụ lọc 470µF)"]
        BAT --> FUSE --> ESTOP
        ESTOP -->|"11.1 - 12.6V"| OPENCR
        ESTOP -->|"11.1 - 12.6V"| BUCK
    end

    subgraph L2["TẦNG 2: PHẦN CỨNG TRÊN ROBOT (ONBOARD)"]
        LIDAR["YDLIDAR G4C (360° 2D, 0.1-12m)"]
        CAM["USB Camera LifeCam HD-3000"]
        US["2x Siêu âm HC-SR04 (Mở rộng)"]
        PI4["Raspberry Pi 4B (4GB, Ubuntu 22.04)"]
        OPENCR["OpenCR 1.0 (STM32F7, IMU, Buzzer)"]
        MOT["2x Dynamixel XM430 + Encoder"]

        BUCK -->|"5V / 3A"| PI4
        BUCK -->|"5V riêng (đỉnh 1A)"| LIDAR
        BUCK -->|"5V"| US
        LIDAR -->|"UART-USB (/dev/ydlidar)"| PI4
        CAM -->|"USB 2.0 (/dev/video0)"| PI4
        US -->|"GPIO + Cầu phân áp 3.3V"| PI4
        PI4 <-->|"USB Serial (/dev/ttyACM0)"| OPENCR
        OPENCR <-->|"TTL Half-Duplex 1 Mbps"| MOT
    end

    subgraph L3["TẦNG 3: TRUYỀN THÔNG & TRẠM ĐIỀU KHIỂN"]
        NET["Router Wi-Fi 5GHz (ZTE H196A)\nCycloneDDS + Chrony (< 0.1 ms)"]
        PC["Remote PC (ThinkPad L490)\nROS 2 Humble + Nav2 + AprilTag + HMI + SQLite"]
        PI4 <-->|"Wi-Fi 5GHz (192.168.1.100)"| NET
        NET <-->|"LAN Ethernet (192.168.1.101)"| PC
    end
```

---

## 3.2. Thiết kế hệ thống nguồn, bảo vệ và sơ đồ mạch đấu nối

### 3.2.1. Phân tích bài toán nguồn thực tế trên robot
Trong quá trình thi công phần cứng, hệ thống nguồn phải thỏa mãn đồng thời 3 yêu cầu nghiêm ngặt:
1. **Cách ly xung dòng khởi động của YDLIDAR G4C:** Động cơ quay của G4C tiêu thụ dòng đỉnh khoảng **`1.0 A`** lúc khởi động; nếu lấy nguồn trực tiếp từ cổng USB của Pi 4 sẽ gây sụt áp tức thời (*brown-out*), làm rớt Wi-Fi hoặc treo máy tính nhúng. Do đó, G4C được cấp nguồn **`5 V` riêng từ mạch Buck DC-DC** kèm tụ hóa lọc nguồn `470 µF`.
2. **Bảo vệ tuyệt đối đường nguồn `3.3 V` và chân GPIO của Raspberry Pi 4:** Mọi cảm biến ngoại vi xuất mức logic `5 V` (như chân `ECHO` của siêu âm `HC-SR04`) **không được đấu thẳng vào GPIO Pi 4** mà bắt buộc qua cầu phân áp điện trở $R_1 = 1\text{ k}\Omega,\; R_2 = 2\text{ k}\Omega$:
   $$V_{\text{GPIO}} = V_{\text{ECHO}} \cdot \frac{R_2}{R_1 + R_2} = 5.0 \cdot \frac{2}{1 + 2} \approx 3.33\text{ V} \tag{3.1}$$
3. **Giám sát điện áp pin và cảnh báo sụt áp liên tục:** Điện áp pin LiPo 3S được đọc từ OpenCR qua `/battery_state` (ngưỡng an toàn xả sâu `11.1 V`), đồng thời cờ sụt áp phần cứng của Pi 4 được giám sát liên tục qua `vcgencmd get_throttled` (`0x0` = nguồn ổn định hoàn toàn).

### 3.2.2. Sơ đồ mạch đấu nối nguồn và tín hiệu

```mermaid
flowchart LR
    subgraph PWR["Nguồn tổng"]
        B["Pin LiPo 3S\n(11.1-12.6V XT60)"] --> F["Cầu chì 10A"] --> S["Công tắc tổng"] --> E["E-STOP (NC)"]
    end

    subgraph DIST["Phân phối nguồn"]
        E -->|"12V"| OCR["OpenCR 1.0"]
        E -->|"12V"| BUCK["Buck 5V / 5A"]
        BUCK -->|"5.1V + Tụ 470µF"| PI["Raspberry Pi 4B"]
        BUCK -->|"5V nhánh riêng"| G4C["YDLIDAR G4C"]
        BUCK -->|"5V"| US_V["2x HC-SR04 (VCC/GND)"]
    end

    subgraph SIG["Tín hiệu & Cảm biến"]
        OCR <-->|"TTL 3-pin Bus"| DXL["2x Dynamixel XM430"]
        OCR <-->|"USB (/dev/ttyACM0)"| PI
        G4C <-->|"USB-UART (/dev/ydlidar)"| PI
        CAM["Camera HD-3000 (/dev/video0)"] <-->|"USB 2.0 (đen)"| PI
        PI -->|"GPIO 23 (TRIG)"| US1["HC-SR04 Trái (+30°)"]
        US1 -->|"ECHO -> 1kΩ -> GPIO 24 -> 2kΩ -> GND"| PI
        PI -->|"GPIO 27 (TRIG)"| US2["HC-SR04 Phải (-30°)"]
        US2 -->|"ECHO -> 1kΩ -> GPIO 22 -> 2kΩ -> GND"| PI
        SW["Công tắc / IR Khay"] -->|"GPIO 5 <-> GND (Pull-up)"| PI
    end
```

### 3.2.3. Bảng tổng hợp kết nối và công suất tiêu thụ

| Thiết bị | Điện áp | Dòng định mức / Đỉnh | Giao tiếp / Chân BCM Pi 4 | Trạng thái triển khai |
|---|---|---|---|---|
| OpenCR 1.0 + 2× Dynamixel | `11.1–12.6 V` | `1.5 A` / `3.5 A` | USB 2.0 (`/dev/ttyACM0`) | Đã hoàn thiện & chạy thực tế |
| Raspberry Pi 4B (4 GB) | `5.1 V` | `1.2 A` / `2.0 A` | Buck 5V → USB-C | Đã hoàn thiện & chạy thực tế |
| YDLIDAR G4C | `5.0 V` | `0.5 A` / `1.0 A` | USB (`/dev/ydlidar`) + 5V riêng | Đã hoàn thiện & chạy thực tế |
| Microsoft LifeCam HD-3000 | `5.0 V` | `0.25 A` | USB 2.0 (`/dev/video0`) | Đã hoàn thiện & hiệu chuẩn |
| 2× Siêu âm `HC-SR04` | `5.0 V` | `30 mA` | `GPIO 23/24` & `27/22` *(phân áp)* | **`[CHƯA THI CÔNG — MỞ RỘNG]`** |
| Cảm biến khay (IR / Limit) | `3.3 V` | `< 5 mA` | `GPIO 5` + `GND` | **`[CHƯA THI CÔNG — MỞ RỘNG]`** |

---

## 3.3. Thiết kế cơ khí khay chứa vật tư y tế

### 3.3.1. Phân tích phương án thiết kế khay chứa
Trong quá trình nghiên cứu, đề tài so sánh hai phương án thiết kế cơ khí đặt trên đỉnh khung TurtleBot3 Waffle (kích thước tổng thể `281 × 306 mm`, in 3D trên máy **Bambu Lab A1 Mini** vùng in `180 × 180 mm`):

| Tiêu chí | Phương án 2 tầng + Cơ cấu đẩy Servo | **Phương án 1 khay phẳng trên LiDAR (Lựa chọn)** |
|---|---|---|
| Trọng tâm & Độ bám bánh | Trọng tâm cao, dễ trượt bánh khi phanh/quay | **Trọng tâm thấp, giữ ổn định odometry & IMU** |
| Che khuất trường quét LiDAR | Cần nhiều trụ đỡ, dễ chắn tia quét 360° | **Chỉ dùng 4 trụ mảnh cao `> 42 mm` vượt đỉnh G4C** |
| Độ phức tạp & Khả năng in 3D | Nhiều chi tiết lắp ghép, dễ kẹt cơ cấu đẩy | **In gọn trên Bambu Lab A1 Mini, độ tin cậy cao** |
| Tính thực tiễn (tương tự AGV Viettel Post) | Giao nhiều đơn nhưng khó thao tác lấy hàng cồng kềnh | **Đặt/lấy thuốc, hộp xét nghiệm, túi máu nhanh và an toàn** |

Từ phân tích trên, phương án **1 khay phẳng có gờ bo chống trượt đặt phía trên LiDAR** (tương tự kết cấu AGV chia chọn hàng hóa công nghiệp) được chọn làm phương án triển khai chính:
- **Khoảng sáng qua LiDAR:** 4 trụ đỡ đường kính mảnh đặt ở 4 góc, chiều cao tối thiểu `50–70 mm` (lớn hơn chiều cao YDLIDAR G4C là `~42 mm`) để mặt phẳng quét laser `360°` ít bị che khuất nhất.
- **Mặt khay:** Bo gờ cao `15–25 mm` xung quanh, lót tấm cao su chống trượt để hộp thuốc/túi máu không xê dịch khi robot tăng tốc hoặc dừng khẩn cấp.

> [!WARNING]
> **[CHƯA HOÀN THÀNH — THI CÔNG IN 3D & LẮP RÁP KHAY HÀNG]**  
> - Các bản vẽ tham số OpenSCAD dự phòng đã lưu tại `cad_3d/` (dùng cho máy in Bambu Lab A1 Mini).  
> - **Cần bổ sung sau khi in 3D:**  
>   1. Chèn **Hình 3.1:** Bản vẽ 3D CAD khay chứa 1 tầng trên đỉnh TurtleBot3 Waffle kèm kích thước chi tiết.  
>   2. Chèn **Hình 3.2:** Ảnh chụp thực tế mô hình robot sau khi lắp hoàn thiện khay chứa, camera phía trước và YDLIDAR G4C.

---

## 3.4. Thiết kế trạm gốc (`ID 0`) và chuẩn hóa thẻ AprilTag

Để hệ thống định vị hai lớp (Nav2 + AprilTag) hoạt động ổn định tại mọi địa điểm triển khai:
- **Chuẩn thẻ mã:** Sử dụng họ **`tag36h11`** (ít nhận diện nhầm hơn QR thường ở khoảng cách xa và độ phân giải thấp), kích thước vùng đen `120 × 120 mm`, tổng kích thước cả viền trắng `150 × 150 mm`, dán phẳng ở cùng độ cao tâm ống kính camera trên robot.
- **Quy ước định danh:** **`ID 0`** là Trạm gốc / Điểm xuất phát `(0, 0, 0°)` và nơi chờ sạc mặc định; các mã **`ID 1..N`** gắn cố định tại cửa các phòng bệnh / khoa xét nghiệm.
- **Trạm dẫn hướng chữ U cho `ID 0` (tùy chọn nâng cao):** Khay chữ U mở miệng loe nhẹ đặt tại trạm gốc giúp định tâm cơ khí bổ trợ khi robot tiến vào và che ánh sáng chói hai bên thẻ mã.

> [!WARNING]
> **[CHƯA HOÀN THÀNH — CHỤP ẢNH TRẠM TIẾP NHẬN THỰC TẾ]**  
> - Chèn **Hình 3.3:** Ảnh chụp bố trí thẻ AprilTag (`ID 0`, `ID 4`, `ID 5`, `ID 6`) tại khu vực thực nghiệm và trạm chữ U (nếu thi công).

---

## 3.5. Phương án mở rộng phần cứng (Siêu âm chống kính & Màn hình 3.5 inch)

> [!WARNING]
> **[MỤC THIẾT KẾ MỞ RỘNG — CHƯA LẮP ĐẶT THỰC TẾ TRÊN XE]**  
> Hai hạng mục dưới đây đã được thiết kế sơ đồ đấu nối và kiểm tra ràng buộc phần cứng, sẵn sàng tích hợp ở giai đoạn hoàn thiện tiếp theo:

1. **Tích hợp 2 cảm biến siêu âm `HC-SR04` (phát hiện cửa kính & kim loại bóng):** Lắp đối xứng góc `±30°` ở mặt trước, xuất dữ liệu chuẩn `sensor_msgs/msg/Range` hòa trộn vào lớp `RangeSensorLayer` của `local_costmap` trong Nav2 để robot dừng/né trước cửa kính trong suốt.
2. **Tích hợp màn hình cảm ứng `3.5 inch SPI (480×320, XPT2046)` trên Pi 4:** Dùng làm màn hình kiosk cục bộ hiển thị trạng thái đơn hàng, nút bấm *"Đã nhận hàng"* ngay trên thân robot và nút `E-STOP` mềm. *(Khi lắp cần kiểm tra tránh trùng chân SPI với chân GPIO siêu âm/cảm biến khay và đảm bảo dòng nguồn 5V dự phòng.)*

---

## 3.6. Kết luận Chương 3

Chương 3 đã trình bày thiết kế tổng thể phần cứng 4 tầng, giải quyết bài toán nguồn riêng cho YDLIDAR G4C và an toàn điện áp GPIO `3.3 V` trên Raspberry Pi 4, đồng thời đưa ra phương án thiết kế cơ khí khay chứa 1 tầng tối ưu trọng tâm và quy chuẩn thẻ AprilTag tại các trạm. Chương 4 sẽ đi sâu vào triển khai phần mềm ROS 2, thuật toán cập bến 3 giai đoạn và giao diện điều khiển HMI.
