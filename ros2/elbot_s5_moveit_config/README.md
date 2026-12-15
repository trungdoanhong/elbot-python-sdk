# ELBOT S-5 · MoveIt 2 và ros2_control trong mô phỏng

[English](README.en.md)

**ELBOT ROS 2 0.2.0 mới được kiểm thử trong mô phỏng, chưa thử trên robot thật.**

Bản thử nghiệm dành cho ROS 2 Jazzy trên Ubuntu 24.04. MoveIt lập kế hoạch bằng OMPL, sau đó ros2_control điều khiển sáu trục trên phần cứng giả lập. API Python có thêm chế độ ngoại tuyến. Không dùng gói này để điều khiển robot thật.

## Chạy nhanh bằng Docker

Cần Docker, mã nguồn gói này và [gói mô hình S-5](https://elbot.vn/vi/buy/urdf/) phiên bản 1.0.0 được cung cấp riêng. Giải nén để có thư mục `elbot_s5_description`. Chạy tại thư mục chứa README này. Nếu đã có image với đầy đủ phụ thuộc, đặt `ELBOT_SIM_IMAGE` thành tên image đó và bỏ qua lệnh build. Nếu cần tạo image, lệnh sau tải các gói từ kho ROS và Ubuntu. Docker chỉ nhận nội dung Dockerfile, không nhận mô hình hay mã nguồn.

```bash
export ELBOT_SIM_IMAGE=elbot-jazzy-sim:local
docker build -t "$ELBOT_SIM_IMAGE" - < test/Dockerfile
```

Đổi đường dẫn dưới đây thành thư mục mô hình trên máy. Mỗi lệnh tạo container riêng, gắn mã nguồn và mô hình ở chế độ chỉ đọc, tắt mạng ngoài và tự xóa container sau khi chạy.

```bash
export ELBOT_DESCRIPTION=/absolute/path/to/elbot_s5_description
bash test/docker.sh
bash test/docker.sh --rviz
```

Chờ ba dòng `Passed demo`, `Passed detour` và `Passed pick-place`. Thêm `--case detour` nếu chỉ muốn chạy một kịch bản. Tuỳ chọn `--rviz` dùng Xvfb nên cửa sổ không xuất hiện trên màn hình máy chủ. Để thao tác trực tiếp, dùng phiên Linux cô lập đã có màn hình và chạy launch theo hướng dẫn bên dưới.

| Bài thử | Điều kiện đạt |
| --- | --- |
| `demo` | Sáu trục di chuyển từ `cad_zero` tới `demo`, có trạng thái trung gian, sai lệch từng khớp dưới 0,002 rad |
| `detour` | Tư thế giữa đường trực tiếp va vào quả cầu. OMPL lập được đường vòng. Các mẫu quỹ đạo và phản hồi đều hợp lệ |
| `pick-place` | Gắn hộp vào `tool0`, nâng, chuyển, nhả và rút tay. Đọc tâm hộp từ cảnh MoveIt sau khi nhả, sai số không vượt 2 mm |

OMPL lấy mẫu ngẫu nhiên. Số điểm và thời gian thực thi có thể thay đổi giữa các lần chạy.

Cấu hình S-5 dùng bước mở rộng RRTConnect 0,25 trong không gian khớp và giới hạn sai lệch khi làm trơn quỹ đạo ở 0,002 rad. MoveIt kiểm tra lại sau khi tính thời gian. Nếu quỹ đạo không hợp lệ, lệnh sẽ dừng trước khi gửi đến controller.

## Phạm vi

- Đọc gói `elbot_s5_description` riêng. Mô hình, mesh và dữ liệu thương mại không nằm trong thư mục này.
- Dựng URDF trong bộ nhớ, chỉ dùng `mock_components/GenericSystem` với giao diện vị trí. Không sửa URDF gốc, không mở USB/TCP, không gọi Python SDK.
- SRDF định nghĩa nhóm `arm` từ `base_link` tới `tool0`, hai tư thế `cad_zero` và `demo`. Chỉ bỏ qua sáu cặp khâu liền kề. Không suy ra điểm Home của máy từ góc 0 CAD.
- Dùng KDL, OMPL RRTConnect và cấu hình MoveIt Simple Controller Manager. Bộ điều khiển nhận quỹ đạo qua `/elbot_sim_arm_controller/follow_joint_trajectory` cho đủ sáu khớp. Chưa có cầu nối từ quỹ đạo này sang G-code.
- Bộ quản lý điều khiển cấu hình ở 100 Hz. Giới hạn 0,5 rad/s và 1 rad/s² chỉ phục vụ mô phỏng. Chưa mô hình hóa quán tính, tải, phanh, dây, độ trễ truyền thông hay tiếp xúc vật lý giữa các vật. Có thể thêm vật cản tĩnh bằng API.
- Không chạy đồng thời với `elbot_driver`, `sim.launch.py` hoặc GUI xuất góc khớp. Các nút này có thể tạo nguồn trạng thái thứ hai hoặc dùng hệ tọa độ khác.

## Thử API Python trên mô hình CAD

Chạy từ thư mục chứa README này với Python 3.9 trở lên, NumPy và gói mô hình S-5 riêng. Chế độ mặc định đọc tệp tại chỗ, không khởi động ROS. Không cần cài SDK từ PyPI.

```bash
export ELBOT_DESCRIPTION=/absolute/path/to/elbot_s5_description
PYTHONPATH=. python3 -B examples/pick_place.py
PYTHONPATH=. python3 -B examples/detour.py
PYTHONPATH=. python3 -B -W error test/test_client.py -v
```

Ví dụ bắt đầu từ tư thế CAD. Tay máy nhấc khối hộp, chuyển ngang, đặt xuống và rút lên. Tọa độ tính theo mét trong hệ `base_link`, góc khớp tính theo radian từ J1 đến J6. Đích đặt là **tâm khối hộp**.

```python
from elbot_moveit import Elbot

with Elbot() as arm:
    (x, y, z), orientation = arm.pose
    arm.add_box("part", (x, y, z - .022), (.035, .035, .040))
    arm.pick("part")
    arm.move_to(x, y, z + .045)
    arm.move_to(x + .025, y - .060, z + .045)
    arm.place((x + .025, y - .060, z - .022))
    arm.move_to(x + .025, y - .060, z + .045)
    print(arm.box_pose("part"))
```

| Thao tác | Quy ước |
| --- | --- |
| `arm.pose`, `arm.joints` | Vị trí và quaternion XYZW của `tool0`, góc sáu khớp trong phiên mô phỏng |
| `arm.plan_joints(q)` | Tạo kế hoạch, chưa đổi vị trí. Đọc `positions`, `times`, `duration` và `planner` |
| `arm.execute(plan)` | Chỉ nhận kế hoạch mới nhất của cùng phiên, dùng một lần. Thay đổi cảnh làm mất hiệu lực kế hoạch |
| `arm.move_joints(q)` | Lập kế hoạch rồi thực thi. Trong chế độ ngoại tuyến, thời gian là thời gian danh định, không chờ theo đồng hồ |
| `arm.move_to(x, y, z, xyzw=None)` | Giải động học ngược cho đích, mặc định giữ hướng. Đường giữa hai điểm có thể cong |
| `arm.add_box(name, center, size)`, `arm.remove_box(name)` | Thêm hoặc gỡ hộp tĩnh song song với các trục của hệ gốc. Kích thước là chiều dài đầy đủ trên từng trục |
| `arm.close_gripper(name)`, `arm.open_gripper()` | Gắn cứng khi đầu công tác cách tâm mặt trên tối đa 5 mm, hoặc nhả tại chỗ. `arm.holding` trả tên vật đang giữ hoặc `None` |
| `arm.pick(name)`, `arm.place(center)` | Đi tới vật để gắp hoặc đi tới tâm đích để nhả. Người dùng chỉ định riêng các điểm nâng, chuyển và rút tay |

Bộ lập kế hoạch ngoại tuyến thử nội suy bậc năm, sau đó thử một số đường vòng có giới hạn. Dùng `detour=False` để chỉ thử đường trực tiếp trong không gian khớp. Kiểm tra từng mẫu theo mesh CAD và hộp đang gắp. Hai khâu cuối có thể tiếp xúc với vật đang giữ. Các hộp tĩnh không được kiểm tra chồng lấn với nhau. Không mô phỏng ngón kẹp, lực, trượt, trọng lực hoặc độ bền của vật. Giá trị sai lệch của ví dụ chỉ phản ánh sai số tính toán. Không dùng để suy ra độ chính xác của máy.

Dữ liệu sai định dạng gây `ValueError`, tên vật không tồn tại gây `KeyError`. Khi gặp `PlanningError`, kiểm tra tư thế, giới hạn hoặc vật cản. Không tìm được đường đi với bộ giải này chưa đủ để kết luận đích nằm ngoài tầm với. Sau lỗi thực thi ROS hoặc cập nhật cảnh không thành công, khởi động lại phiên mô phỏng sạch.

## Kiểm tra ngoại tuyến

Cần có Docker đang chạy, ảnh cục bộ `ros:jazzy-ros-base`, Python 3 với NumPy, PyYAML và thư mục mô hình có sẵn. Chạy trong thư mục gói với biến ELBOT_DESCRIPTION trỏ tới thư mục chứa `urdf/elbot_s5.urdf`.

```bash
export ELBOT_DESCRIPTION=/absolute/path/to/elbot_s5_description
bash test/offline.sh
```

Script dùng ID ảnh hiện có và chạy với `--pull=never --network=none`. Mã và mô hình được gắn chỉ đọc. CMake chỉ cấu hình và build trong thư mục tạm. Không chạy bước install. Script cần Docker truy cập được hai đường dẫn nguồn. Nếu thiếu phụ thuộc, dừng và xem log.

Đường thử là phép nội suy đa thức bậc năm từ tư thế CAD đến demo trong 3 giây, lấy mẫu cách nhau 25 ms. Đây là thời gian danh định của dữ liệu thử. Phép đo TF2 chờ từng mẫu riêng, không đánh giá thời gian thực. Với mỗi cặp mesh không kề nhau, phép chiếu tách rời chứng minh hai bao lồi không giao nhau tại mẫu đó. Nếu không tìm được trục tách, kiểm thử trả lỗi để xem xét. Kết quả không đảm bảo giữa hai mẫu hoặc trong môi trường thật.

## Chạy MoveIt trong workspace ROS 2 có sẵn

Cần môi trường mô phỏng cô lập đã có MoveIt 2, ros2_control, ros2_controllers, thông điệp tương ứng và hai gói ELBOT đã nạp vào ROS. RViz2 cùng plugin MotionPlanning là tùy chọn. Chỉ chạy trong môi trường riêng, không gắn thiết bị, không có kết nối mạng ngoài hoặc nút điều khiển robot thật. Điều kiện kiểm tra domain và LOCALHOST không thay thế cách ly mạng.

Trong container Linux chỉ có giao diện mạng `lo`, đặt hai gói vào thư mục `src/` của workspace. Tại thư mục gốc của workspace, chạy lệnh sau.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-select elbot_s5_description elbot_s5_moveit_config
```

Trong mỗi terminal, nạp môi trường và chuyển vào thư mục mã nguồn.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=86
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
cd src/elbot_s5_moveit_config
```

Terminal thứ nhất dùng `ros2 launch elbot_s5_moveit_config mock.launch.py`. Có thể chọn `rviz:=true` khi đã có trình xem. Launch chờ hai spawner kích hoạt thành công trước khi khởi động move_group.

Terminal thứ hai chạy từ thư mục mã nguồn của gói.

```bash
python3 test/verify_moveit.py
```

Theo mặc định, phép thử kiểm tra plugin giả lập, bộ điều khiển, trạng thái ban đầu, yêu cầu OMPL lập kế hoạch, các mốc thời gian và tính hợp lệ từng điểm. Chỉ trong môi trường cô lập trên, tùy chọn `--execute-mock` yêu cầu MoveIt chuyển quỹ đạo cho bộ điều khiển giả lập và đối chiếu góc cuối với mục tiêu trong dung sai 0,002 rad. Script kiểm tra thêm từng vị trí thu được từ `/joint_states`. Khởi động lại mô phỏng ở tư thế ban đầu trước khi lặp phép thử.

## Bài thử vật cản và ROS Action

Dùng riêng mẫu CAD S-5 1.0.0. Kịch bản trong `scripts/scenario.py` đặt một quả cầu bán kính 45 mm tại vị trí cổ tay khi J1 đi qua 0,45 rad. Từ tư thế CAD ban đầu, đích là J1 = 0,90 rad, các khớp còn lại bằng 0. Vật cản được đặt trong hệ `base_link`.

**Tầng hình học.** `test/obstacle_geometry.py` kiểm tra các đỉnh mesh khâu 6 nằm trong quả cầu ở giữa đường thẳng. Sau đó chương trình thử lần lượt các mức nâng J2 và yêu cầu khoảng cách giữa hộp bao từng khâu và quả cầu đạt ít nhất 10 mm ở mỗi mẫu. Hộp bao có thể làm loại cả phương án thực tế vẫn hợp lệ. Đây là kiểm tra rời rạc, không đảm bảo khoảng cách giữa các mẫu. Chạy từ thư mục gói, với biến ELBOT_DESCRIPTION như trên.

```bash
python3 -B -W error test/obstacle_geometry.py /tmp/elbot_detour.json
```

**Tầng giao tiếp.** Khi có các gói thông điệp ROS tương ứng và đã nạp workspace mô phỏng, đưa tệp JSON trên vào container cô lập. Lệnh sau dùng action có tên ngẫu nhiên, tiến trình phát lại tại chỗ và phản hồi vị trí bằng đúng giá trị yêu cầu. Bài thử xác minh định dạng và giao tiếp. Nó không nạp plugin ros2_control hoặc mô hình động lực học.

```bash
python3 -B test/ros_loopback.py /tmp/elbot_detour.json
```

**Tầng MoveIt.** Khi các plugin đã có sẵn, dùng phiên mô phỏng mới theo mục trên với đúng một nguồn joint_states. Thử trước ở chế độ lập kế hoạch. Yêu cầu cảnh ban đầu trống. Script xác minh tư thế giữa hợp lệ trước khi thêm vật cản và có tiếp xúc với đúng vật cản sau khi thêm. Script kiểm tra hai đầu, yêu cầu OMPL lập kế hoạch, kiểm tra các điểm trên đường và các điểm nội suy bổ sung bằng dịch vụ kiểm tra trạng thái. Cuối cùng, script gỡ vật cản và kiểm tra lại tư thế giữa. Lần chạy thứ hai chỉ dành cho hệ thống mô phỏng cô lập dùng GenericSystem. Không dùng các lệnh này trong mạng có robot thật.

```bash
python3 test/verify_moveit.py --obstacle
python3 test/verify_moveit.py --obstacle --execute-mock
```

Hai tầng đầu giúp xác định lỗi trước khi chạy thử tích hợp. Cần chạy tầng MoveIt để kiểm tra planner và bộ điều khiển cùng nhau.

## Kiểm tra giao tiếp và chạy lại toàn bộ

Trong container Linux riêng chỉ có giao diện mạng `lo`, không gắn thiết bị, dùng workspace đã build và nạp `install/setup.bash`. Chạy từ thư mục mã nguồn gói với domain 86, LOCALHOST, không có tiến trình ROS khác. Các lệnh dưới đây không tải hoặc cài thêm gói.

```bash
export ROS_DOMAIN_ID=86
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -B test/ros_client_fixture.py
```

Bài thử trên tạo dịch vụ và action ROS 2 tạm thời để kiểm tra giao thức của `Elbot(backend="moveit")`. Máy chủ thử chỉ trả về điểm đầu và điểm cuối. Nó kiểm tra cập nhật cảnh, trạng thái gắn vật, đích gửi cho controller, phản hồi và hai trường hợp từ chối. Chạy riêng, tuyệt đối không chạy đồng thời với `mock.launch.py`.

Khi có đủ plugin, chạy lệnh sau trong container mới với cùng điều kiện cô lập. Lệnh kiểm tra phụ thuộc rồi khởi động lại mô phỏng cho từng trường hợp gồm tư thế demo, tránh quả cầu và gắp thả. Chương trình trả mã khác 0 nếu thiếu gói hoặc có phép thử thất bại.

```bash
python3 -B test/integration.py
```

Thêm `--rviz` khi có màn hình. Kiểm tra tự động chờ plugin MotionPlanning kết nối với nhóm arm. Cần xem trực tiếp mô hình, trục, vật cản và quỹ đạo hiển thị. Để chạy riêng ví dụ gắp thả trên MoveIt, khởi động một phiên `mock.launch.py` mới trước khi chạy `python3 -B examples/pick_place.py --backend moveit`. Chế độ này dùng dịch vụ lập kế hoạch của MoveIt, kiểm tra lại các mẫu trước khi gửi action và đối chiếu góc khớp phản hồi. Nếu thiếu dịch vụ, API sẽ báo lỗi và không tự chuyển sang bộ giải ngoại tuyến.

## Đọc log và xử lý lỗi

- Nếu xuất hiện `Missing ROS packages`, kiểm tra đã nạp workspace và có đủ phụ thuộc trong image. Image ROS base nguyên bản thiếu MoveIt và bộ điều khiển.
- Nếu cảnh đã có vật hoặc có nhiều nguồn góc khớp, đóng phiên trước đó và chạy lại trong container mới. Sau khi gắn hoặc nhả, MoveIt tự chuyển hộp giữa cảnh và đầu công tác.
- Trong RViz, dùng nhóm `arm`, hệ gốc `base_link`. Bật `MotionPlanning → Planning Request → Query Goal State` để chỉnh đích bằng chuột. Mặc định lớp đích được ẩn để dễ xem màu của robot.
- Mô phỏng không có cảm biến độ sâu hay dịch vụ nhận dạng vật. Thông báo thiếu nguồn OctoMap hoặc `/recognize_objects` không ảnh hưởng tới vật cản được thêm bằng API. Không có tính năng phát hiện người hay vật ngoài mô hình.
- Docker có thể không cấp lịch thời gian thực. Chu kỳ 100 Hz là cấu hình mục tiêu. Kiểm tra log `Overrun` khi đánh giá thời gian. Khi dừng, `pal_statistics` có thể báo context đã đóng. Kiểm tra thêm trạng thái thoát của các tiến trình.
- Trên Jazzy ARM64 với MoveIt 2.12.4, launch giữ thư viện Simple Controller Manager trong tiến trình `move_group` đến lúc thoát để tránh lỗi khi hủy callback. Thiết lập này chỉ áp dụng cho tiến trình đó.
