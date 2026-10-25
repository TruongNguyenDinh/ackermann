# ackermann

## Git và Docker

Clone cả repository rồi mở **thư mục gốc** trong VS Code hoặc chạy
`docker compose up -d --build` tại thư mục gốc. Docker mount toàn bộ repository
vào `/home/rosdev/ros2_ws`; các package ROS vẫn ở `src/`. Container Compose
có tên `ros2_humble`. Trong container, chạy `cd /home/rosdev/ros2_ws && git
status` để xem thay đổi, và build bằng `colcon build` sau khi source ROS Humble.

## Luu map
```bash
# Lưu ảnh occupancy grid (để xem bằng map_server/RViz)
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '/home/rosdev/ros2_ws/maps/my_map'}}"

# Lưu pose graph (bắt buộc để dùng cho localization sau này)
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/home/rosdev/ros2_ws/maps/my_map'}"
```
