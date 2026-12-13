# Ackermann Bringup

Hai launch này ghép các launch sẵn có cho **xe thật**. Không chạy Gazebo.
Chỉ chạy một chế độ tại một thời điểm để tránh trùng node SLAM, Nav2 và TF.

## Chuẩn bị trong container

Trên máy host, vào container ROS. Tên container có thể khác; xem bằng
`docker ps --format '{{.Names}}'` nếu lệnh dưới đây không tìm thấy nó:

```bash
docker exec -it ros2_humble bash
```

Trong container, build package rồi source ROS và workspace:

```bash
source /opt/ros/humble/setup.bash
cd /home/rosdev/ros2_ws
colcon build --packages-up-to ackermann_bringup
source install/setup.bash
```

Teleop chỉ cần trên máy tính điều khiển, không cần cài trên Pi. Nếu máy tính
chưa có teleop, cài trong ROS container của máy tính:

```bash
sudo apt-get update
sudo apt-get install -y ros-humble-teleop-twist-keyboard
```

## Bringup 1: Quét map bằng teleop từ máy tính

**Terminal 1, trong container:**

```bash
source /opt/ros/humble/setup.bash
source /home/rosdev/ros2_ws/install/setup.bash
ros2 launch ackermann_bringup mapping.launch.py
```

Mọi node đều được liệt kê ngay trong `mapping.launch.py`; SLAM dùng
`ackermann_odometry/config/slam.yaml` ở chế độ `mapping`. Nó chạy
`robot_state_publisher`, MCU bridge, SLLiDAR, `ackermann_odometry_cpp`,
`slam_toolbox` và `ackermann_kinematics` một lần. Không chạy Nav2.

Teleop chạy trên máy tính điều khiển, không chạy trên Pi. Docker của máy tính
và Pi cần dùng `network_mode: host`, cùng mạng LAN, cùng `ROS_DOMAIN_ID` và
`ROS_LOCALHOST_ONLY=0`. Pi đang dùng `ROS_DOMAIN_ID=0`; cấu hình máy tính cùng
giá trị. Trong terminal ROS trên máy tính:

```bash
source /opt/ros/humble/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel
```

Pi chạy MCU bridge, LiDAR, odometry, SLAM và node kinematics; nó nhận `/cmd_vel`
qua ROS 2. Launch không chạy teleop hay RViz trên Pi. Lệnh `/cmd_vel` là `Twist`
theo m/s và rad/s, đi qua node kinematics hiện tại; không phải góc servo chuẩn
hóa. Bắt đầu ở tốc độ thấp và xác nhận bộ điều khiển phần cứng đã nhận lệnh an
toàn.

**Sau khi quét xong:** dừng teleop trên máy tính, giữ launch mapping trên Pi
đang chạy, rồi lưu pose graph SLAM vào thư mục map được mount từ host Pi:

```bash
ros2 run saver save_map my_map   # -> /home/rosdev/ros2_ws/maps/my_map.{posegraph,data,pgm,yaml}
```

Tên có dấu `/` được dùng nguyên làm đường dẫn. Lệnh tương đương bằng tay:

```bash
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/home/rosdev/ros2_ws/maps/my_map'}"
```

## Bringup 2: Chạy xe tự động

Sau khi lệnh lưu map thành công, dừng launch quét map ở terminal 1 bằng
`Ctrl+C`. Chạy launch chính thức trong container đã source workspace:

```bash
source /opt/ros/humble/setup.bash
source /home/rosdev/ros2_ws/install/setup.bash
ros2 launch ackermann_bringup robot.launch.py
```

Launch này không khởi chạy RViz, phù hợp với Pi không có giao diện đồ họa. Mọi
node đều được liệt kê ngay trong `robot.launch.py`: description, bridge, LiDAR,
odometry, `slam_toolbox` ở chế độ `localization`
với map đã serialize tại `/home/rosdev/ros2_ws/src/maps/my_map`, kinematics và
Nav2. `slam_toolbox` cung cấp `/map` và `map -> odom`; không khởi chạy
`map_server` riêng để tránh hai nguồn map. Nếu map nằm ở chỗ khác, truyền
`slam_map_file:=/đường/dẫn/my_map` (không có đuôi file). `params_file` chọn
file cấu hình Nav2 khác. Kích thước xe (wheelbase, track, bán kính bánh, góc lái
tối đa) chỉ sửa ở **một chỗ**: `ackermann_description/config/robot.yaml`.

## Phần cứng cần có

Cả hai launch tự gọi `ackermann_mcu_bridge` và `sllidar_ros2` A1. Mặc định
ESP32 nối UART qua `/dev/ttyAMA0` (460800 baud trên Pi hiện tại), LiDAR nối USB tại
`/dev/ttyUSB0` (115200 baud). Có thể truyền `mcu_port:=...` hoặc
`lidar_port:=...` nếu tên cổng khác. Trên Pi, GPIO14 (pin 8, TX) nối MCU RX;
GPIO15 (pin 10, RX) nối MCU TX; nối chung GND (pin 6). Đây là UART mức logic
3.3 V, không đưa tín hiệu 5 V vào GPIO. Bật UART hardware và tắt serial login
console trên Pi host (không phải trong container) bằng `sudo raspi-config`
→ Interface Options → Serial Port, thêm `dtoverlay=disable-bt` vào
`/boot/firmware/config.txt` để UART PL011 ra GPIO14/15 (baud không lệch khi Pi
hạ xung), khởi động lại rồi kiểm tra `/dev/ttyAMA0` tồn tại.
Driver phát `/scan` với `frame_id=laser`; bridge phát `/joint_states`,
`/imu/data` và gửi lệnh bánh/servo về ESP32 theo
[giao thức MCU](../ackermann_mcu_bridge/README.md). Firmware ESP32 phải triển
khai chiều nhận lệnh và watchdog theo tài liệu đó. Node odometry duy nhất
phát TF `odom -> base_footprint`. Không chạy `joint_state_publisher` demo
hoặc bridge thứ hai cùng lúc.

Khi driver và bridge đã chạy, có thể kiểm tra nguồn dữ liệu trước khi lái:

```bash
ros2 topic echo --once /scan
ros2 topic echo --once /joint_states
```

## Chạy trên Raspberry Pi bằng Docker

Build trong container ROS 2 Humble trên Pi (`aarch64`). Không chép `build/`,
`install/`, `log/` từ laptop `x86_64` vì executable C++ không dùng chung kiến
trúc. Trên Pi, `/home/rosdev/robot_ws` được mount vào
`/home/rosdev/ros2_ws/src`; source package và thư mục `maps/` nằm trong mount
này để map tồn tại khi container được tạo lại. Đặt map đã lưu tại
`/home/rosdev/robot_ws/maps/my_map.*` trước khi chạy định vị.

Trong container Pi, kiểm tra trước khi cấp lệnh chuyển động:

```bash
uname -m                         # Pi 64-bit: aarch64
source /opt/ros/humble/setup.bash
cd /home/rosdev/ros2_ws
colcon build --packages-up-to ackermann_bringup
source install/setup.bash
ls -l src/maps/my_map.*          # cần khi chạy robot.launch.py
ls -l /dev/ttyAMA0 /dev/ttyUSB0    # UART MCU và USB LiDAR
ros2 pkg prefix ackermann_bringup
ros2 pkg prefix ackermann_mcu_bridge
ros2 pkg prefix sllidar_ros2
```

Chạy đúng một trong hai launch trên Pi; launch sẽ mở UART MCU và USB LiDAR. Launch
quét map nhận lệnh teleop từ máy tính qua ROS 2. Launch tự hành không mở RViz.
Xác nhận dữ liệu và TF trước khi cấp lệnh chuyển động:

```bash
ros2 topic echo --once /joint_states
ros2 topic echo --once /imu/data
ros2 topic echo --once /scan
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo base_footprint laser
```

Container Pi cần `network_mode: host` để DDS khám phá máy tính trong LAN và
quyền truy cập thiết bị UART/USB (nhóm `dialout` cho `/dev/ttyAMA0` và
LiDAR). Kiểm tra `docker compose ps`, `docker exec -it ros2_humble bash`,
`/dev/ttyAMA0` và `/dev/ttyUSB0` trước khi launch. `sllidar_ros2/` hiện
là Git repository lồng, chưa được repo chính theo dõi. Nếu chép toàn bộ
workspace bằng `rsync`, phải chép cả thư mục `src/sllidar_ros2`. Nếu clone
riêng repo chính trên Pi, lấy đúng bản driver đang dùng trước khi build:

```bash
cd /home/rosdev/ros2_ws/src
git clone https://github.com/Slamtec/sllidar_ros2.git
git -C sllidar_ros2 checkout 34300099fadfc772965962dec837bf436706188f
```

Nếu laptop và Pi cùng `ROS_DOMAIN_ID=0`, chỉ chạy một nguồn cho mỗi TF/topic
điều khiển (`/odom`, `/joint_states`, `/scan`, Nav2) để tránh dữ liệu trùng.

Bridge trên Pi đã gửi gói lệnh tới MCU; firmware ESP32 **chưa có trong
repository** và phải tuân theo giao thức cùng watchdog trong README của
`ackermann_mcu_bridge`. Không thể xác nhận xe thật chạy chỉ bằng build trên
laptop. Kiểm tra chiều bánh/góc lái ở tốc độ thấp trước khi bật Nav2.

Bridge phát joint state của bánh sau từ encoder và trạng thái **ước lượng**
cho hai bánh trước. Góc lái trước là góc lệnh; servo không có cảm biến phản hồi.
Vị trí quay bánh trước cũng không có encoder.
