# CHƯƠNG 1. TỔNG QUAN VỀ ĐỀ TÀI

## 1.1. Bối cảnh và nhu cầu ứng dụng Robot tự hành trong y tế

Trong kỷ nguyên Cách mạng Công nghiệp 4.0, tự động hóa không còn giới hạn trong dây chuyền nhà máy mà đã mở rộng mạnh mẽ sang lĩnh vực dịch vụ và chăm sóc sức khỏe. Tại các bệnh viện hiện đại, hoạt động hậu cần nội viện (*Hospital Intra-logistics*) chiếm một tỷ trọng lớn thời gian làm việc của điều dưỡng và nhân viên y tế. Các tác vụ lặp đi lặp lại như vận chuyển thuốc từ khoa Dược tới các khoa điều trị, chuyển mẫu bệnh phẩm tới phòng Xét nghiệm, giao túi máu khẩn cấp hay luân chuyển hồ sơ bệnh án đòi hỏi:

- **Độ chính xác và đúng thời điểm:** Đặc biệt với các vật tư khẩn cấp (túi máu theo nhóm máu, thuốc cấp cứu, mẫu xét nghiệm cần xử lý nhanh).
- **Tính an toàn sinh học và giảm lây nhiễm chéo:** Giảm tiếp xúc trực tiếp tại các khu vực cách ly, khoa truyền nhiễm hoặc phòng hồi sức tích cực (ICU).
- **Khả năng vận hành linh hoạt trong không gian năng động:** Hành lang bệnh viện luôn có người đi bộ, cáng bệnh, xe đẩy, ghế chờ bằng inox và cửa kính — khác hoàn toàn với nhà xưởng có vạch dẫn cố định.

Sự ra đời của **Robot di động tự hành (AMR – Autonomous Mobile Robot)** là bước tiến vượt bậc so với xe tự hành truyền thống (**AGV – Automated Guided Vehicle**). Trong khi AGV phụ thuộc vào hạ tầng cố định như băng từ dưới sàn hoặc vạch màu, AMR có thể tự nhận thức môi trường xung quanh bằng cảm biến LiDAR, IMU và camera để tự lập bản đồ, tự định vị và tự tìm đường vòng khi gặp vật cản bất ngờ.

| Tiêu chí so sánh | AGV truyền thống | AMR (Hướng nghiên cứu của đề tài) |
|---|---|---|
| **Hạ tầng dẫn đường** | Cần dán băng từ, vẽ line hoặc gắn cảm biến dưới sàn | Không cần cải tạo sàn; tự lập bản đồ bằng LiDAR + SLAM |
| **Xử lý vật cản bất ngờ** | Dừng tại chỗ chờ vật cản rời đi | Tự động cập nhật `local_costmap` và tính đường vòng mới |
| **Thay đổi lộ trình / phòng mới** | Tốn công tháo lắp lại đường dẫn vật lý | Cập nhật nhanh tọa độ phòng và mã AprilTag trong Database |
| **Độ chính xác dừng tại trạm** | Phụ thuộc vị trí thẻ từ cố định | Kết hợp Nav2 + thị giác máy tính (AprilTag 3D) đạt cấp centimet |
| **Phù hợp môi trường bệnh viện** | Thấp (khó thi công băng từ trên sàn bệnh viện đang hoạt động) | Cao (triển khai linh hoạt, an toàn khi di chuyển chung với người) |

> [!WARNING]
> **[CHƯA HOÀN THÀNH — CHÈN HÌNH ẢNH MINH HỌA]**  
> - Chèn **Hình 1.1:** Một số mẫu robot vận chuyển y tế thương mại trên thế giới (ví dụ: TUG của Aethon, Moxi của Diligent Robotics hoặc AGV/AMR vận chuyển nội bộ).

---

## 1.2. Tình hình nghiên cứu trong và ngoài nước

### 1.2.1. Trên thế giới
Nhiều hệ thống robot vận chuyển bệnh viện đã được thương mại hóa thành công như **TUG (Aethon, Mỹ)**, **Relay (Savioke, Mỹ)** hay **Keenon Medical Robot (Trung Quốc)**. Các sản phẩm này tích hợp đồng thời LiDAR 2D/3D, camera độ sâu, siêu âm chống kính và phần mềm điều phối đội xe (*Fleet Management*). Tuy nhiên, chi phí đầu tư của các hệ thống thương mại rất cao (hàng chục nghìn USD mỗi thiết bị) và mã nguồn đóng, gây khó khăn cho việc tùy biến theo điều kiện hạ tầng bệnh viện tại Việt Nam.

Về mặt học thuật và cộng đồng mã nguồn mở, **ROS 2 (Robot Operating System 2)** kết hợp **Nav2** và **SLAM Toolbox** (Macenski et al., 2021) đã trở thành chuẩn công nghiệp cho phát triển AMR nhờ kiến trúc phân tán theo chuẩn **DDS**, không phụ thuộc một nút trung tâm duy nhất (*Single Point of Failure*) như ROS 1.

### 1.2.2. Tại Việt Nam
Các đề tài nghiên cứu và đồ án tốt nghiệp tại các trường đại học kỹ thuật trong nước (như ĐH Bách khoa Đà Nẵng, ĐH Bách khoa TP.HCM, ĐH Bách khoa Hà Nội) đã bước đầu triển khai thành công mô hình robot tự hành dùng ROS/ROS 2, Raspberry Pi 4 và LiDAR 2D giá rẻ (RPLIDAR A1M8, YDLIDAR). Tuy nhiên, qua khảo sát các đồ án gần đây (ví dụ các mô hình AMR nhà kho chạy ROS 2 cơ bản), vẫn còn tồn tại **4 hạn chế phổ biến**:

1. **Chỉ dừng ở định vị Nav2 thuần:** Robot thả điểm đích thủ công trên RViz2 với sai số dừng `5–20 cm` và không đảm bảo hướng mặt xe vuông góc với vị trí tiếp nhận hàng.
2. **Dễ lỗi trong môi trường thực tế phức tạp:** Thiếu cấu hình lọc tia LiDAR chuyên biệt cho vật thể mảnh/kim loại phản xạ mạnh (chân bàn ghế inox) và dễ bị lệch định vị (*tracking jump*) khi có người đi ngang.
3. **Thiếu giao diện vận hành thân thiện cho người dùng cuối:** Người sử dụng (như nhân viên bệnh viện) không thể mở terminal gõ lệnh ROS 2 hay dùng RViz2 để gọi robot giao hàng.
4. **Thiếu cơ chế an toàn và quản trị dữ liệu:** Chưa có phân quyền Kỹ sư (`DEV`) / Người vận hành (`USER`), chưa có cơ sở dữ liệu vật tư y tế, chưa có cơ chế tự động hủy nhiệm vụ về trạm khi pin yếu và chưa có công cụ đánh giá định lượng sai số thực nghiệm.

---

## 1.3. Những thách thức kỹ thuật của đề tài

Khi triển khai robot tự hành từ môi trường mô phỏng lên phần cứng thực tế phục vụ hành lang bệnh viện, đề tài phải giải quyết 5 thách thức kỹ thuật cốt lõi:

1. **Nhiễu cảm biến LiDAR 2D và đặc thù vật cản nội viện:**  
   Cảm biến LiDAR 2D giá rẻ (`YDLIDAR G4C`) nhạy với hiện tượng bóng tia (*veiling/shadow points*), dễ xuất hiện chấm nhiễu rời trên bản đồ; đồng thời tia laser hồng ngoại có thể xuyên qua cửa kính hoặc phản xạ gương trên chân ghế inox mảnh. Nếu lọc nhiễu quá mạnh (`speckle filter`), robot sẽ xóa mất luôn tia phản xạ từ chân ghế inox và đâm vào vật cản.
2. **Sai số cộng dồn và giới hạn độ chính xác dừng của Nav2:**  
   Với độ phân giải bản đồ tiêu chuẩn `0.05 m/pixel` (5 cm/ô) và dung sai đích `xy_goal_tolerance` từ `0.08–0.25 m`, Nav2 thuần không thể đảm bảo robot đỗ lặp lại chính xác từng centimet và song song tuyệt đối trước vị trí nhận hàng.
3. **Hiện tượng nhòe chuyển động (*Motion Blur*) trên camera giá rẻ:**  
   Khi dùng webcam USB phổ thông (`320×240`) ở chế độ phơi sáng tự động trong phòng, tốc độ màn trập chậm khiến mã AprilTag bị nhòe ngang mỗi khi robot xoay nhẹ, làm mất dấu nhận diện ngay trong quá trình căn chỉnh cập bến.
4. **Độ trễ mạng và đồng bộ thời gian trong kiến trúc phân tán:**  
   Khi truyền dữ liệu `/scan`, `/odom`, `/tf` và `/image_raw` giữa Raspberry Pi 4 và Remote PC qua Wi-Fi, nếu băng thông kém hoặc đồng hồ hệ thống giữa hai máy lệch nhau, bộ lọc `tf2` và `slam_toolbox` sẽ liên tục loại bỏ gói tin hoặc gây giật bản đồ.
5. **Yêu cầu an toàn vận hành và trải nghiệm người dùng bệnh viện:**  
   Hệ thống phải dễ sử dụng đối với nhân viên y tế không biết lập trình, có nút dừng khẩn cấp (`E-STOP`), tránh kẹt tại trạm khi xuất phát (`Undock`) và tự động quay về trạm gốc khi điện áp pin xuống ngưỡng nguy hiểm.

---

## 1.4. Mục tiêu và định hướng giải pháp của đề tài

Từ các phân tích trên, đề tài đề xuất và xây dựng giải pháp tổng thể gồm **5 trụ cột chính**:

1. **Thiết lập hạ tầng truyền thông ổn định:** Sử dụng mạng Wi-Fi 5 GHz nội bộ độc lập (IP tĩnh), giao thức **CycloneDDS** và đồng bộ thời gian **Chrony** (sai lệch `< 0.1 ms`) giữa Raspberry Pi 4B và Remote PC.
2. **Tối ưu nhận thức và điều hướng thực chiến:** Tách riêng 2 cấu hình `laser_filters` (bật `speckle` cho SLAM để bản đồ sạch; tắt `speckle` cho Nav2 để bắt chân ghế inox), kết hợp công cụ lọc nhiễu bản đồ hậu kỳ bằng OpenCV và bộ điều khiển bám quỹ đạo **Regulated Pure Pursuit (RPP)** vượt qua cửa hẹp ổn định.
3. **Cập bến chính xác hai giai đoạn bằng AprilTag 3D:** Khóa phơi sáng thủ công nhanh (`v4l2-ctl`) triệt tiêu nhòe ảnh khi xoay; áp dụng thuật toán căn chỉnh **3 giai đoạn** từ ma trận tư thế 3D (`tag36h11`) kèm khóa an toàn bằng tia LiDAR chính diện, giúp robot tự đứng chính tâm và song song với mặt phẳng trạm tiếp nhận.
4. **Xây dựng phần mềm Trạm điều khiển HMI & Cơ sở dữ liệu phân quyền:** Phát triển ứng dụng PyQt5 (`Hospital AMR Control Station`) kết hợp SQLite tách biệt rõ tài khoản **`DEV`** (cấu hình bản đồ, gán `Tag ID` theo tọa độ thực, quản lý danh mục vật tư y tế, đo hiệu năng, ghi Rosbag) và **`USER`** (chọn thuốc/túi máu/tài liệu và phòng đích chỉ qua vài thao tác bấm), kèm cơ chế `Undock` và tự động quay về trạm gốc `ID 0` khi hoàn thành hoặc khi pin `≤ 11.1 V`.
5. **Đánh giá định lượng minh bạch:** Tích hợp trực tiếp các công cụ đo đạc (tỉ lệ giảm nhiễu bản đồ, đếm số lần nhảy TF `map → odom`, ghi Rosbag xuất CSV, đo tải CPU/RAM/Hz) để kiểm chứng hệ thống bằng số liệu thực tế.

---

## 1.5. Kết luận Chương 1

Chương 1 đã trình bày bối cảnh ứng dụng robot tự hành trong hậu cần bệnh viện, tổng hợp tình hình nghiên cứu trong và ngoài nước, đồng thời chỉ ra rõ các thách thức kỹ thuật khi triển khai trên phần cứng thật. Từ đó, đề tài xác định định hướng giải pháp kết hợp **SLAM – Nav2 – Thị giác máy tính AprilTag 3D – Trạm điều khiển HMI có cơ sở dữ liệu phân quyền** trên nền tảng **ROS 2 Humble**. Chương 2 sẽ đi sâu vào cơ sở lý thuyết toán học và phân tích lựa chọn các thành phần phần cứng, phần mềm cho hệ thống.
