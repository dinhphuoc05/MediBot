# ĐẠI HỌC ĐÀ NẴNG
# TRƯỜNG ĐẠI HỌC BÁCH KHOA
## KHOA ĐIỆN TỬ VÀ TRÍ TUỆ NHÂN TẠO

*(Chèn logo Trường `images/logo_dhbk.jpg` bên trái và logo Khoa `images/logo_khoa_dt_ttnt.png` bên phải trên trang bìa Word)*

---

# ĐỒ ÁN TỐT NGHIỆP
## NGÀNH: KỸ THUẬT ĐIỆN TỬ – VIỄN THÔNG

### ĐỀ TÀI:
# NGHIÊN CỨU, THIẾT KẾ VÀ XÂY DỰNG HỆ THỐNG ROBOT TỰ HÀNH VẬN CHUYỂN VẬT TƯ Y TẾ ỨNG DỤNG SLAM, NAV2 VÀ ĐỊNH VỊ CHÍNH XÁC BẰNG THỊ GIÁC MÁY TÍNH (APRILTAG) TRÊN NỀN TẢNG ROS 2

| Thông tin | Chi tiết |
|---|---|
| **Người hướng dẫn** | KS. Lê Hồng Nam |
| **Sinh viên thực hiện** | Lê Đình Phước |
| **Mã số sinh viên** | 106210014 |
| **Lớp** | **`[CHƯA ĐIỀN — ĐIỀN MÃ LỚP CỦA BẠN, VD: 21DT1]`** |

**Đà Nẵng, năm `[CHƯA ĐIỀN — THÁNG/NĂM BẢO VỆ]`**

---

## TÓM TẮT NỘI DUNG

Trong bối cảnh chuyển đổi số ngành y tế và yêu cầu tự động hóa công tác hậu cần nội viện, việc vận chuyển thuốc men, mẫu bệnh phẩm, túi máu và hồ sơ bệnh án giữa các khoa phòng vẫn phụ thuộc chủ yếu vào nhân lực thủ công, tiềm ẩn nguy cơ quá tải, nhầm lẫn và lây nhiễm chéo. Đề tài **"Nghiên cứu, thiết kế và xây dựng hệ thống Robot tự hành vận chuyển vật tư y tế ứng dụng SLAM, Nav2 và định vị chính xác bằng thị giác máy tính (AprilTag) trên nền tảng ROS 2"** tập trung giải quyết bài toán xây dựng một hệ thống robot di động tự hành (AMR) hoàn chỉnh từ tầng phần cứng nhúng, tầng thuật toán điều hướng đến tầng ứng dụng điều phối y tế.

Hệ thống sử dụng kiến trúc phân tán hai tầng gồm **tầng phần cứng trên robot** (TurtleBot3 Waffle, Raspberry Pi 4B, OpenCR 1.0, động cơ Dynamixel XM430, cảm biến LiDAR 2D YDLIDAR G4C và camera USB) kết nối qua mạng Wi-Fi 5 GHz chuyên dụng (CycloneDDS, đồng bộ thời gian Chrony) với **tầng trạm điều khiển trung tâm** (Ubuntu 22.04, ROS 2 Humble). Các đóng góp kỹ thuật chính của đề tài gồm:

1. **Lập bản đồ và điều hướng thực chiến:** Kết hợp `slam_toolbox`, chuỗi lọc nhiễu `laser_filters` cấu hình riêng biệt cho SLAM và Nav2 (nhằm phát hiện chân bàn ghế inox mảnh), lọc nhiễu hậu kỳ bằng OpenCV, định vị AMCL và bộ bám quỹ đạo Regulated Pure Pursuit (RPP).
2. **Định vị và cập bến chính xác hai lớp bằng thị giác máy tính (AprilTag 3D):** Khắc phục sai số dừng của Nav2 thuần (`8–20 cm`) bằng bộ điều khiển căn chỉnh 3 giai đoạn dựa trên ma trận tư thế 3D của thẻ `tag36h11` kết hợp khóa an toàn LiDAR chính diện, đưa robot vào chính tâm và song song với mặt phẳng trạm tiếp nhận.
3. **Trạm điều khiển HMI công nghiệp và Cơ sở dữ liệu phân quyền (`DEV` / `USER`):** Xây dựng phần mềm `Hospital AMR Control Station` (PyQt5 + SQLite) tích hợp buồng lái trực quan (*Cockpit HUD*), quản lý danh mục phòng theo mã `Tag ID`, danh mục vật tư y tế, lịch sử đơn giao nhận, cơ chế tự động quay về trạm gốc (`ID 0`) khi hoàn thành hoặc khi pin yếu (`≤ 11.1 V`), cùng bộ công cụ Rosbag và đo kiểm định lượng.

Nội dung quyển đồ án được chia thành **5 chương**:
- **Chương 1:** Tổng quan về đề tài.
- **Chương 2:** Cơ sở lý thuyết và lựa chọn phương án thiết kế.
- **Chương 3:** Thiết kế phần cứng, sơ đồ mạch và cơ khí khay chứa.
- **Chương 4:** Xây dựng phần mềm điều khiển ROS 2, thuật toán AprilTag và giao diện HMI.
- **Chương 5:** Thực nghiệm, đánh giá kết quả và hướng phát triển.

---

## LỜI NÓI ĐẦU VÀ LỜI CẢM ƠN

Trong những năm gần đây, sự phát triển mạnh mẽ của trí tuệ nhân tạo, thị giác máy tính, hệ thống nhúng và truyền thông không dây đã đưa Robot tự hành (AMR) trở thành giải pháp công nghệ thiết yếu trong các bệnh viện thông minh và khu công nghiệp hiện đại. Việc nghiên cứu và làm chủ trọn vẹn một hệ thống robot tự hành trên nền tảng ROS 2 không chỉ giúp hệ thống hóa kiến thức chuyên ngành Kỹ thuật Điện tử – Viễn thông mà còn tạo tiền đề ứng dụng thực tiễn cao.

Em xin gửi lời cảm ơn chân thành và sâu sắc nhất tới **KS. Lê Hồng Nam**, người đã tận tình định hướng, góp ý chuyên môn, chỉ ra các yêu cầu thực tế khắt khe về độ chính xác định vị và tính ứng dụng cho bệnh nhân trong suốt quá trình em thực hiện đồ án tốt nghiệp này.

Em cũng xin trân trọng cảm ơn quý Thầy Cô **Khoa Điện tử và Trí tuệ nhân tạo – Trường Đại học Bách khoa, Đại học Đà Nẵng** đã truyền đạt kiến thức và tạo điều kiện thuận lợi trong suốt thời gian học tập tại trường.

Do thời gian và điều kiện trang thiết bị còn hạn chế, đồ án không tránh khỏi những thiếu sót nhất định. Em rất mong nhận được những ý kiến đóng góp quý báu từ quý Thầy Cô trong Hội đồng bảo vệ để tiếp tục hoàn thiện hệ thống.

*Đà Nẵng, ngày `...` tháng `...` năm `...`*  
**Sinh viên thực hiện**  
**Lê Đình Phước**

---

## LỜI CAM ĐOAN

Em xin cam đoan đề tài **"Nghiên cứu, thiết kế và xây dựng hệ thống Robot tự hành vận chuyển vật tư y tế ứng dụng SLAM, Nav2 và định vị chính xác bằng thị giác máy tính (AprilTag) trên nền tảng ROS 2"** là công trình nghiên cứu và thực hiện của bản thân em dưới sự hướng dẫn của **KS. Lê Hồng Nam**. Các số liệu đo đạc, kết quả thực nghiệm và chương trình phần mềm trình bày trong báo cáo là trung thực; mọi tài liệu, thư viện mã nguồn mở tham khảo đều được trích dẫn rõ ràng tại Danh mục tài liệu tham khảo.

**Sinh viên thực hiện**  
**Lê Đình Phước**

---

## DANH MỤC CÁC TỪ VIẾT TẮT

| Từ viết tắt | Tiếng Anh | Tiếng Việt |
|---|---|---|
| **AGV** | Automated Guided Vehicle | Xe tự hành dẫn đường cố định |
| **AMCL** | Adaptive Monte Carlo Localization | Định vị Monte Carlo thích nghi |
| **AMR** | Autonomous Mobile Robot | Robot di động tự hành |
| **CSV** | Comma-Separated Values | Định dạng tệp bảng dữ liệu phân tách dấu phẩy |
| **DDS** | Data Distribution Service | Dịch vụ phân phối dữ liệu thời gian thực |
| **DWB** | Dynamic Window Approach (Nav2) | Bộ điều khiển cửa sổ động |
| **E-STOP** | Emergency Stop | Dừng khẩn cấp |
| **FOV** | Field of View | Trường nhìn của cảm biến / camera |
| **GPIO** | General-Purpose Input/Output | Chân vào/ra đa dụng |
| **HMI** | Human-Machine Interface | Giao diện người – máy |
| **IMU** | Inertial Measurement Unit | Cảm biến đo quán tính |
| **LiDAR** | Light Detection and Ranging | Cảm biến đo khoảng cách bằng tia laser |
| **Nav2** | ROS 2 Navigation Stack | Bộ khung điều hướng tự động trên ROS 2 |
| **PID** | Proportional – Integral – Derivative | Bộ điều khiển Tỉ lệ – Tích phân – Vi phân |
| **QoS** | Quality of Service | Chất lượng dịch vụ truyền thông |
| **ROS 2** | Robot Operating System 2 | Hệ điều hành phát triển robot thế hệ 2 |
| **RPP** | Regulated Pure Pursuit | Bộ bám quỹ đạo Pure Pursuit có điều tiết |
| **SBC** | Single-Board Computer | Máy tính nhúng đơn bo |
| **SLAM** | Simultaneous Localization and Mapping | Định vị và lập bản đồ đồng thời |
| **TF / TF2** | Transform Library | Thư viện quản lý biến đổi hệ tọa độ |
| **URDF** | Unified Robot Description Format | Định dạng mô tả hình học và động học robot |

---

## MỞ ĐẦU

### 1. Tính cấp thiết của đề tài
Tại các bệnh viện tuyến tỉnh và tuyến trung ương, khối lượng vận chuyển nội viện (thuốc điều trị, túi máu, mẫu xét nghiệm, hồ sơ bệnh án và vật tư tiêu hao) diễn ra liên tục với tần suất cao. Phương thức vận chuyển thủ công bằng nhân viên y tế dễ dẫn đến quá tải nhân lực, chậm trễ trong các ca cấp cứu, nhầm lẫn vật tư giữa các khoa phòng và tăng nguy cơ lây nhiễm chéo tại khu vực cách ly.

Sự kết hợp giữa **Robot di động tự hành (AMR)**, **nền tảng mã nguồn mở ROS 2**, **cảm biến LiDAR 2D** và **thị giác máy tính (AprilTag)** cho phép xây dựng giải pháp vận chuyển tự động không cần cải tạo hạ tầng sàn nhà (không cần dán băng từ hay đường ray như AGV truyền thống), có khả năng tự lập bản đồ, tự né người đi bộ/vật cản và đỗ chính xác trước từng phòng bệnh với sai số cấp centimet.

### 2. Mục tiêu của đề tài
- Nghiên cứu và làm chủ kiến trúc phân tán của **ROS 2 Humble**, cơ chế truyền thông thời gian thực **DDS**, cây tọa độ **TF2**, thuật toán **Graph-Based SLAM** và bộ điều hướng **Nav2**.
- Khắc phục các bài toán thực tế trên phần cứng thật: nhiễu cảm biến LiDAR, vật cản kim loại bóng (chân bàn/ghế inox), cửa hẹp, mất định vị khi có người đi bộ và hiện tượng nhòe hình camera khi robot xoay.
- Xây dựng thuật toán **định vị và cập bến chính xác hai lớp (Nav2 + AprilTag 3D)** giúp robot tự đứng chính tâm và song song hoàn toàn trước mặt thẻ mã của từng phòng bệnh/trạm gốc (`ID 0`).
- Thiết kế và triển khai phần mềm **Trạm điều khiển HMI công nghiệp** tích hợp **Cơ sở dữ liệu SQLite phân quyền `DEV`/`USER`**, cơ chế bảo vệ an toàn đa lớp (`E-STOP`, khóa LiDAR cận, tự động về trạm khi pin yếu `≤ 11.1 V`) và bộ công cụ đo kiểm thực nghiệm định lượng.

### 3. Đối tượng và phạm vi nghiên cứu
- **Đối tượng nghiên cứu:** Hệ thống robot di động vi sai hai bánh (TurtleBot3 Waffle) tích hợp cảm biến YDLIDAR G4C, camera USB và máy tính nhúng Raspberry Pi 4B, vận hành trong môi trường hành lang và phòng làm việc mô phỏng môi trường nội viện.
- **Phạm vi nghiên cứu:**
  - Môi trường hoạt động trên mặt sàn phẳng 2D (trong cùng một tầng, chưa bao gồm điều khiển thang máy).
  - Tập trung tối ưu định vị, lập bản đồ, điều hướng tránh vật cản, cập bến chính xác bằng AprilTag `tag36h11`, quản trị dữ liệu giao nhận và đánh giá định lượng qua thực nghiệm thực tế.
  - Phần khay chứa vật tư áp dụng thiết kế 1 tầng gọn nhẹ trên đỉnh robot; mở rộng cảm biến siêu âm chống cửa kính được đề xuất thiết kế mạch và tích hợp ở mức mở rộng.

### 4. Phương pháp nghiên cứu
- **Nghiên cứu lý thuyết:** Tìm hiểu tài liệu khoa học và tài liệu kỹ thuật chính thức của ROS 2 Humble, `slam_toolbox`, Nav2, `apriltag_ros` và động học robot vi sai hai bánh.
- **Thiết kế và thực nghiệm trên phần cứng thật:** Triển khai trực tiếp trên bộ phần cứng TurtleBot3 Waffle + YDLIDAR G4C + Raspberry Pi 4B + Remote PC; ghi nhận dữ liệu bằng `rosbag2` và đo kiểm sai số vật lý trực tiếp bằng thước đo.
- **Đánh giá định lượng:** So sánh dữ liệu trước và sau khi lọc nhiễu, so sánh sai số dừng giữa Nav2 thuần với Nav2 + AprilTag 3D, và so sánh tải CPU/RAM giữa các bộ điều khiển.
