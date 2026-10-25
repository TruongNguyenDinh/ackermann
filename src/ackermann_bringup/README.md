# Ackermann Bringup

Hai launch này ghép các launch sẵn có cho **xe thật**. Không chạy Gazebo.
Chỉ chạy một chế độ tại một thời điểm để tránh trùng node SLAM, Nav2 và TF.

## Chuẩn bị trong container

Trên máy host, vào container ROS. Tên container có thể khác; xem bằng
`docker ps --format '{{.Names}}'` nếu lệnh dưới đây không tìm thấy nó:

```bash
docker exec -it stupefied_ellis bash
```

Trong container, build package rồi source ROS và workspace:

```bash
source /opt/ros/humble/setup.bash
cd /home/rosdev/ros2_ws
colcon build --packages-select ackermann_bringup
source install/setup.bash
```

Nếu chưa có teleop bàn phím, cài `ros-humble-teleop-twist-keyboard` trong
container bằng tài khoản có quyền cài gói:

```bash
sudo apt-get update
sudo apt-get install -y ros-humble-teleop-twist-keyboard
```

## Quét và lưu map

**Terminal 1, trong container:**

```bash
source /opt/ros/humble/setup.bash
source /home/rosdev/ros2_ws/install/setup.bash
ros2 launch ackermann_bringup mapping.launch.py
```

Launch dùng `ackermann_odometry/launch/sim_slam.launch.py` với
`ackermann_odometry/config/slam.yaml` ở chế độ `mapping`. Nó chạy
`robot_state_publisher`, `ackermann_odometry_cpp`, `slam_toolbox` và
`ackermann_kinematics` một lần. Không chạy Nav2.

**Terminal 2, cũng trong container:** từ host mở terminal thứ hai rồi vào
container:

```bash
docker exec -it stupefied_ellis bash
```

Source môi trường và chạy teleop. Terminal chạy launch không chuyển phím
tương tác vào `teleop_twist_keyboard`.

```bash
source /opt/ros/humble/setup.bash
source /home/rosdev/ros2_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel
```

Lệnh `/cmd_vel` là `Twist` theo m/s và rad/s, đi qua node kinematics hiện tại;
không phải góc servo chuẩn hóa. Bắt đầu ở tốc độ thấp và chỉ chạy khi bộ
điều khiển phần cứng đã nhận được lệnh một cách an toàn.

**Sau khi quét xong:** dừng teleop ở terminal 2, giữ terminal 1 đang chạy,
rồi lưu pose graph SLAM đúng đường dẫn mà cấu hình định vị dùng:

```bash
mkdir -p /home/rosdev/ros2_ws/maps
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/home/rosdev/ros2_ws/maps/my_map'}"
```

## Chạy định vị và Nav2

Sau khi lệnh lưu map thành công, dừng launch quét map ở terminal 1 bằng
`Ctrl+C`. Chạy launch chính thức trong container đã source workspace:

```bash
source /opt/ros/humble/setup.bash
source /home/rosdev/ros2_ws/install/setup.bash
ros2 launch ackermann_bringup robot.launch.py
```

Launch tái sử dụng `ackermann_navigation/launch/bringup_localization.launch.py`.
Luồng đó chạy description, odometry, `slam_toolbox` ở chế độ `localization`
với map đã serialize tại `/home/rosdev/ros2_ws/maps/my_map`, kinematics và
Nav2. `slam_toolbox` cung cấp `/map` và `map -> odom`; không khởi chạy
`map_server` riêng để tránh hai nguồn map. `params_file` và `wheelbase` là
tham số launch có thể truyền khi cần, ví dụ `wheelbase:=0.3187`.

## Phần cứng cần có

Cả hai launch yêu cầu driver LiDAR độc lập phát `/scan` với `frame_id=laser`
và bridge MCU phát `/joint_states` cho hai bánh sau. Package
`ackermann_mcu_bridge` đã có node nhận gói nhị phân từ ESP32, nhưng hai launch
chưa tự chạy node này; firmware và cổng USB thực tế chưa được kiểm chứng.
Driver RPLIDAR cũng chưa nằm trong workspace. Node odometry hiện đọc vận tốc
bánh từ `/joint_states` và là nguồn
duy nhất cho TF `odom -> base_footprint`. Node kinematics hiện xuất lệnh
`/steering_controller/commands` và `/wheel_velocity_controller/commands`;
bridge điều khiển phần cứng phải nhận các topic đó hoặc có adapter phù hợp.
Không chạy `joint_state_publisher` demo cùng dữ liệu encoder xe thật.

Khi driver và bridge đã chạy, có thể kiểm tra nguồn dữ liệu trước khi lái:

```bash
ros2 topic echo --once /scan
ros2 topic echo --once /joint_states
```

## Chuyển từ laptop sang Raspberry Pi

Chép **source** của workspace sang Pi rồi build lại trong container ROS 2
Humble trên Pi (`aarch64`). Không chép `build/`, `install/`, `log/` từ laptop
`x86_64` vì các file thực thi C++ không dùng chung kiến trúc. Giữ nguyên
đường dẫn trong container `/home/rosdev/ros2_ws/src` và
`/home/rosdev/ros2_ws/maps/my_map` vì launch và cấu hình SLAM đang dùng các
đường dẫn đó. Thư mục `maps/` nằm **ngoài** bind mount source của Docker hiện
tại, nên đồng bộ source không tự mang theo map. Nếu đã tạo map trên laptop,
chép riêng các file pose graph `my_map.*` vào đúng thư mục `maps/` trên Pi.

Trong container Pi, kiểm tra trước khi cấp lệnh chuyển động:

```bash
uname -m                         # Pi 64-bit: aarch64
source /opt/ros/humble/setup.bash
cd /home/rosdev/ros2_ws
colcon build --packages-up-to ackermann_bringup ackermann_mcu_bridge
source install/setup.bash
ls -l maps/my_map.*              # cần khi chạy robot.launch.py
ls -l /dev/serial/by-id/         # xác định cổng MCU và LiDAR
ros2 pkg prefix ackermann_bringup
ros2 pkg prefix ackermann_mcu_bridge
```

Chạy bridge riêng theo [hướng dẫn MCU](../ackermann_mcu_bridge/README.md),
chạy driver RPLIDAR riêng, rồi xác nhận dữ liệu và TF trước khi khởi chạy
mapping hoặc Nav2:

```bash
ros2 topic echo --once /joint_states
ros2 topic echo --once /imu/data
ros2 topic echo --once /scan
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo base_footprint laser
```

Dockerfile và `devcontainer.json` hiện yêu cầu `--gpus=all`; Compose cũng yêu
cầu GPU và `/dev/dri`. Các thiết lập này dành cho laptop và có thể làm
container Pi không khởi động nếu Pi không đáp ứng. Cần có cấu hình Docker Pi
phù hợp trước khi triển khai; việc thay đổi cấu trúc Docker sẽ được thống
nhất riêng. Container phải nhìn thấy **cả** thiết bị serial ESP32 và LiDAR.
Nếu laptop và Pi cùng `ROS_DOMAIN_ID=0`, chỉ chạy một nguồn cho mỗi TF/topic
điều khiển (`/odom`, `/joint_states`, `/scan`, Nav2) để tránh dữ liệu trùng.

Hiện node kinematics mới phát lệnh ROS đến
`/steering_controller/commands` và `/wheel_velocity_controller/commands`.
MCU bridge mới nhận dữ liệu đo, **chưa gửi lệnh về ESP32**; do đó build và có
path Nav2 chưa đủ để bánh xe thật chạy. Cần hoàn thiện giao thức lệnh xuống
MCU, giới hạn an toàn và kiểm tra chiều bánh/góc lái ở tốc độ thấp trước khi
cho Nav2 điều khiển. Không thể xác nhận hành vi của phần cứng chỉ bằng build
trên laptop.

Bridge hiện chỉ phát joint state của **hai bánh sau**. Khi
`publish_joint_states:=false` trong bringup, các joint động của bánh trước
chưa có nguồn joint state, nên RViz có thể thiếu TF cho bánh trước. Cần đưa
góc lái lệnh và vị trí quay bánh trước vào `/joint_states` khi tích hợp điều
khiển thật; góc lái từ lệnh chỉ là ước lượng vì servo không có phản hồi.
