# Chạy mô phỏng ELBOT ROS 2 lần đầu

**Bản này chỉ được kiểm thử trong mô phỏng, chưa thử trên robot thật.**

[English](README.md) · [Tài liệu trên elbot.vn](https://elbot.vn/vi/python-sdk/#ros2) · [Mô phỏng 3D với MoveIt](elbot_s5_moveit_config/README.md)

## Thử ngay trong Terminal

Bạn cần Git, Bash và Docker đang chạy với Linux containers. Nếu dùng Windows, mở WSL2 đã kết nối với Docker. Không cần có robot, mô hình 3D, ROS hoặc pip trên máy. Chọn một thư mục chưa có thư mục con `elbot-python-sdk`. Nếu đã có bản mới nhất của nhánh main, mở thư mục gốc của kho và bỏ qua hai dòng đầu.

```bash
git clone --depth 1 https://github.com/trungdoanhong/elbot-python-sdk.git
cd elbot-python-sdk
docker pull ros:jazzy-ros-base
bash ros2/quickstart.sh
```

Nếu Docker đã có image này, bạn có thể bỏ qua dòng `docker pull`. Script lấy SDK ngay trong mã nguồn, biên dịch hai gói ROS rồi chạy thử trong container không có mạng ngoài. Mã nguồn được gắn ở chế độ chỉ đọc. Sau khi biên dịch, bạn sẽ thấy các dòng sau.

```text
ELBOT-SIM | 6 joints | simulation only
Simulated J6 = 47.00 deg
A0 = 2048 | D3 = 1 -> 0
X = 0.455 m | verified
PASS ELBOT ROS 2 basic simulation
```

Script đã đọc sáu khớp, đưa J6 đến 47°, đọc A0, bật rồi tắt D3 và xác nhận X đạt 0,455 m. Container sẽ tự đóng. Bài thử này chỉ hiển thị văn bản. Muốn xem robot 3D, bạn cần gói mô hình S-5 riêng và hướng dẫn MoveIt ở đầu trang.

## Tự gửi lệnh

Từ thư mục gốc của kho, chạy lệnh sau.

```bash
bash ros2/quickstart.sh --shell
```

Sau dòng PASS, chờ dấu nhắc Bash rồi nhập các lệnh sau trong chính cửa sổ đó. Góc J6 nằm ở vị trí thứ sáu trong danh sách, khoảng 0,8203 rad tương ứng 47°. D3 là phần tử thứ tư của mảng values.

```bash
ros2 topic echo --once /elbot_sim/joint_states
ros2 service call /elbot_sim/elbot/get_outputs elbot_interfaces/srv/GetOutputs "{}"
ros2 action send_goal /elbot_sim/elbot/move elbot_interfaces/action/Move "{kind: 1, target: [0.460, 0.12, 0.30], speed: 0.01, acceleration: 0.05, jerk: 0.5}"
ros2 topic echo --once /elbot_sim/elbot/pose
exit
```

Kết quả cần có `SUCCEEDED`, `verified: true` và `x: 0.46`. Mô phỏng cơ bản lưu riêng tọa độ XYZ và góc khớp. Đổi X sẽ không làm sáu góc khớp thay đổi. Gõ `exit` để kết thúc. Mỗi lượt chạy bắt đầu từ môi trường mới.

## Khi gặp lỗi

- Không thấy `quickstart.sh` hoặc thiếu `elbot` — tải đầy đủ nhánh main từ GitHub. ZIP ROS 2 và tag 0.2.0 trước đây chưa có tiện ích này.
- Docker chưa sẵn sàng — mở Docker rồi kiểm tra `docker info` trong cùng cửa sổ.
- Thiếu image — chạy `docker pull ros:jazzy-ros-base` khi có Internet.
- Không thấy topic — dùng dấu nhắc trong phiên `--shell`. Cửa sổ khác trên máy không kết nối với ROS trong container.
- Thiếu pip hoặc unzip trong image — chạy script từ thư mục gốc trên máy. Script không dùng hai công cụ này trong container.

Xem [mã Python của bài thử](quick_check.py) hoặc [hướng dẫn biên dịch trực tiếp trên Ubuntu 24.04](https://elbot.vn/vi/python-sdk/#ros2-basic).
