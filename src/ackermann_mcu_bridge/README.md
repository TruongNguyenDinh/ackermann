# ESP32-S3 ↔ Raspberry Pi: `ackermann_mcu_bridge`

Tài liệu này là **hợp đồng dữ liệu phiên bản 1** để viết firmware ESP32-S3.
Node C++ `mcu_bridge` trên Pi nhận gói nhị phân qua USB serial và công bố dữ
liệu encoder/IMU cho ROS 2 Humble. Firmware và cổng USB thực tế chưa được kiểm
tra trên xe. Giao thức này **chỉ truyền dữ liệu đo từ ESP32 lên Pi**; chưa có
gói lệnh lái, tốc độ động cơ, E-stop hoặc phản hồi góc servo theo chiều ngược lại.

## 1. Mẫu đo ESP32 cần tạo

Mỗi gói chứa **một mẫu cùng thời điểm**: timestamp, count tích lũy hai bánh
sau, IMU ICM-20948 đã bù bias/lọc nhẹ, và trạng thái hợp lệ. Chụp timestamp
và hai count gần lúc đọc IMU nhất có thể. Giao thức v1 chỉ có **một** timestamp;
nếu các cảm biến lấy mẫu ở những thời điểm cách xa nhau, phải đồng bộ trên
ESP32 hoặc thiết kế phiên bản giao thức khác.

| Dữ liệu | Kiểu trên dây | Đơn vị/quy ước |
| --- | --- | --- |
| `sample_time_us` | `uint64` | Micro giây đơn điệu từ khi ESP32 khởi động; không phải Unix/ROS time. Nên dùng `esp_timer_get_time()` rồi chuyển sang `uint64_t`. |
| `left_count`, `right_count` | `int64` | Count **tích lũy**, có dấu, tại hai bánh sau; hai count phải tăng khi xe tiến. Giữ bộ đếm qua các lần gửi gói. |
| `ax, ay, az` | `float32` | m/s², gồm cả tác động trọng lực, trục đúng `imu_link`. |
| `gx, gy, gz` | `float32` | rad/s, đã bù bias; `gz > 0` khi xe quay trái quanh trục Z hướng lên. |
| `mx, my, mz` | `float32` | µT; ghi `0.0` và xóa cờ hợp lệ nếu chưa dùng từ kế. |
| `temperature` | `float32` | °C; ghi `0.0` nếu chưa đọc. |
| `sequence` | `uint32` | Tăng 1 sau mỗi gói, được phép tràn từ `0xffffffff` về `0`. |

Theo thông số bạn cung cấp, encoder đếm X2 và **27.000 count = 1 vòng trục
bánh**, đường kính bánh **126 mm**. Cần đo lại chiều đếm và xác nhận 27.000
count/vòng trên **cả hai bánh**. Pi tính vận tốc từ `Δcount/Δt`; ESP32 không
cần gửi vận tốc, vị trí `x,y`, yaw hay góc lái đo được. Servo S20F không có
phản hồi góc nên không thể tạo ra giá trị góc lái thực từ các trường này.

### Lọc IMU ở ESP32

1. Khi xe đứng yên, lấy nhiều mẫu gyro để ước lượng bias từng trục; trừ bias
   trước khi gửi. Không hiệu chuẩn gyro lúc động cơ đang làm xe quay.
2. Đổi gyro từ độ/giây sang **rad/s** (`× π/180`), gia tốc từ `g` sang
   **m/s²** (`× 9.80665`), từ kế sang **µT**. Không xóa thành phần trọng lực
   khỏi gia tốc nếu chưa có thuật toán bù trọng lực đúng.
3. Nếu cần giảm nhiễu, lọc thông thấp nhẹ gyro/gia tốc. Ví dụ bộ lọc bậc một
   `y[k] = y[k-1] + α(x[k] - y[k-1])`, với
   `α = Δt/(τ + Δt)` và `τ = 1/(2πf_c)`. Chọn `f_c` theo dữ liệu đo thực tế;
   lọc quá mạnh gây trễ góc cua. Timestamp vẫn là **thời điểm lấy mẫu**, không
   phải lúc hoàn thành lọc hoặc gửi USB.
4. Đặt cờ IMU hợp lệ chỉ khi phép đọc mới thành công, các số hữu hạn và mức
   hiệu chuẩn chấp nhận được. Từ kế dễ nhiễu gần động cơ; chưa hiệu chuẩn thì
   để cờ từ kế bằng 0. Không gửi `NaN`/`Inf` như một phép đo hợp lệ.

`imu_link` hiện có trong URDF nhưng vị trí/hướng lắp thật chưa được xác minh.
Firmware phải quy đổi dấu/trục về hệ `imu_link` trước khi gửi. Node odometry
trên Pi dùng `gz` cùng encoder và chờ hai topic có cùng timestamp.

## 2. Khung nhị phân trên USB serial

**Trình tự bắt buộc:** tạo đúng 72 byte `raw` → tính CRC trên `raw[0..69]` →
ghi CRC vào `raw[70..71]` → mã hóa toàn bộ 72 byte bằng **COBS** → gửi byte
`0x00` kết thúc. Không thêm ký tự xuống dòng, JSON, header ASCII hoặc log
debug trên cùng cổng dữ liệu. Không gửi trực tiếp `sizeof(struct)` vì compiler
có thể thêm padding.

- Mọi số nguyên và bit của `float32` dùng **little-endian**; `float32` là
  IEEE-754; `int64` âm dùng biểu diễn bù hai.
- CRC-16/CCITT-FALSE: đa thức `0x1021`, giá trị đầu `0xffff`, không reflect,
  `xorout=0`. Tính **trước COBS**, chỉ trên 70 byte đầu. Ghi CRC little-endian.
- Vì `raw` dài 72 byte (<254), khung COBS dài **73 byte**, sau đó một byte
  `0x00`: tổng **74 byte/gói**. Bridge bỏ khung lỗi và giới hạn phần COBS ở
  128 byte. Dấu `0x00` chỉ được xuất hiện ở cuối khung.

| Offset từ đầu `raw` | Số byte | Trường | Giá trị |
| ---: | ---: | --- | --- |
| 0 | 1 | `version` | Luôn `0x01` |
| 1 | 1 | `flags` | Bit 0 `imu_valid`, bit 1 `mag_valid`; các bit còn lại ghi 0 |
| 2 | 4 | `sequence` | `uint32` |
| 6 | 8 | `sample_time_us` | `uint64` |
| 14 | 8 | `left_count` | `int64` |
| 22 | 8 | `right_count` | `int64` |
| 30 | 4 | `ax` | `float32` m/s² |
| 34 | 4 | `ay` | `float32` m/s² |
| 38 | 4 | `az` | `float32` m/s² |
| 42 | 4 | `gx` | `float32` rad/s |
| 46 | 4 | `gy` | `float32` rad/s |
| 50 | 4 | `gz` | `float32` rad/s |
| 54 | 4 | `mx` | `float32` µT |
| 58 | 4 | `my` | `float32` µT |
| 62 | 4 | `mz` | `float32` µT |
| 66 | 4 | `temperature` | `float32` °C |
| 70 | 2 | `crc16` | CRC của byte 0–69 |

`flags=0x01`: IMU hợp lệ, từ kế chưa hợp lệ. `flags=0x03`: cả hai hợp lệ.
Nếu IMU và từ kế lỗi, vẫn gửi timestamp/count và xóa cả hai bit; bridge sẽ
chỉ phát `/joint_states`. Nếu chỉ từ kế hợp lệ (bit 1), bridge vẫn có thể phát
`/imu/mag`. Không đổi ý nghĩa của các bit trong cùng `version=1`.

### Mẫu C++ để đóng gói trên ESP32-S3

Đây là phần đóng gói độc lập với thư viện ICM-20948/encoder. Dùng đối tượng
USB serial thực tế của board thay cho `Serial` nếu firmware chọn cổng khác.

```cpp
#include <cstddef>
#include <cstdint>
#include <cstring>

struct Sample {
  uint8_t flags;
  uint32_t sequence;
  uint64_t time_us;
  int64_t left_count, right_count;
  float ax, ay, az, gx, gy, gz, mx, my, mz, temperature;
};

void put_u32(uint8_t* dst, uint32_t value) {
  for (int i = 0; i < 4; ++i) dst[i] = static_cast<uint8_t>(value >> (8 * i));
}
void put_u64(uint8_t* dst, uint64_t value) {
  for (int i = 0; i < 8; ++i) dst[i] = static_cast<uint8_t>(value >> (8 * i));
}
void put_f32(uint8_t* dst, float value) {
  static_assert(sizeof(float) == 4, "Protocol needs IEEE-754 float32");
  uint32_t bits;
  std::memcpy(&bits, &value, 4);
  put_u32(dst, bits);
}

uint16_t crc16_ccitt_false(const uint8_t* data, size_t length) {
  uint16_t crc = 0xffff;
  for (size_t i = 0; i < length; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int bit = 0; bit < 8; ++bit)
      crc = static_cast<uint16_t>((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
  }
  return crc;
}

// Chỉ dùng cho raw dài 72 byte (<254): output cần ít nhất 73 byte.
size_t cobs_encode_72(const uint8_t* raw, uint8_t* output) {
  size_t code_at = 0, written = 1;
  uint8_t code = 1;
  for (size_t i = 0; i < 72; ++i) {
    if (raw[i] == 0) {
      output[code_at] = code;
      code_at = written++;
      code = 1;
    } else {
      output[written++] = raw[i];
      ++code;
    }
  }
  output[code_at] = code;
  return written;  // Luôn là 73 với 72 byte đầu vào.
}

template<typename SerialPort>
void send_sample(SerialPort& port, const Sample& s) {
  uint8_t raw[72] = {};
  raw[0] = 1;
  raw[1] = s.flags & 0x03;
  put_u32(raw + 2, s.sequence);
  put_u64(raw + 6, s.time_us);
  put_u64(raw + 14, static_cast<uint64_t>(s.left_count));
  put_u64(raw + 22, static_cast<uint64_t>(s.right_count));
  put_f32(raw + 30, s.ax);  put_f32(raw + 34, s.ay);
  put_f32(raw + 38, s.az);  put_f32(raw + 42, s.gx);
  put_f32(raw + 46, s.gy);  put_f32(raw + 50, s.gz);
  put_f32(raw + 54, s.mx);  put_f32(raw + 58, s.my);
  put_f32(raw + 62, s.mz);  put_f32(raw + 66, s.temperature);
  const uint16_t crc = crc16_ccitt_false(raw, 70);
  raw[70] = static_cast<uint8_t>(crc);
  raw[71] = static_cast<uint8_t>(crc >> 8);

  uint8_t encoded[73];
  const size_t size = cobs_encode_72(raw, encoded);
  port.write(encoded, size);
  port.write(static_cast<uint8_t>(0));
}
```

Trong vòng lấy mẫu, đọc đồng bộ count và IMU, lưu
`sample.time_us = static_cast<uint64_t>(esp_timer_get_time())`, lọc/bù bias,
điền các trường (`Sample sample{}` để trường chưa dùng bằng 0),
`send_sample(Serial, sample)`, rồi tăng `sequence`. Dùng tốc
độ gửi khởi đầu **100 Hz** để kiểm tra; đây là giá trị thử, không phải tần số
đã đo hoặc yêu cầu cố định. 74 byte × 100 Hz ≈ **7,4 kB/s** dữ liệu ứng dụng.
ESP32-S3 có thể dùng USB native hoặc USB-UART tùy board; chọn đúng cổng trong
firmware và đúng thiết bị `/dev/ttyACM*` hoặc `/dev/ttyUSB*` trên Pi. Bridge
cấu hình mặc định `460800` baud; trên USB CDC native giá trị này có thể chỉ
là thiết lập danh nghĩa.

### Vector mẫu để so byte

Cho `flags=0x01`, `sequence=1`, `sample_time_us=1_000_000`, hai count bằng 0,
`ax=ay=gx=gy=gz=mx=my=mz=0`, `az=9.80665`, `temperature=25.0`:

- CRC phải bằng **`0xb89a`**; `raw[70..71] = 9a b8`.
- Toàn bộ dữ liệu gửi trên USB gồm **74 byte**, hex như sau; byte cuối là
  delimiter `00`:

```text
04 01 01 01 01 01 04 40 42 0f 01 01 01 01 01 01
01 01 01 01 01 01 01 01 01 01 01 01 01 01 01 01
01 01 01 01 01 01 05 0a e8 1c 41 01 01 01 01 01
01 01 01 01 01 01 01 01 01 01 01 01 01 01 01 01
01 01 01 01 05 c8 41 9a b8 00
```

So vector này **trước khi nối encoder và IMU** sẽ giúp tìm lỗi endianness,
CRC, offset hoặc COBS trong firmware. Nếu chuỗi khác, không đổi parser Pi để
"chữa" gói; kiểm tra thứ tự đóng gói trước.

## 3. Bridge trên Pi xử lý gói thế nào?

Node kiểm tra COBS, độ dài 72, `version=1`, CRC và timestamp. Nó mở lại cổng
khi mất kết nối. Timestamp uptime của MCU được neo vào ROS time từ mẫu đầu;
không chép thẳng uptime thành `header.stamp`. Count được đổi sang vị trí bánh
theo `2π × (count - count_mốc)/27000` rad; vận tốc theo
`2π × Δcount/(27000 × Δt)` rad/s. Mẫu đầu sau khi kết nối/reset hoặc khoảng
ngắt lớn hơn `max_sample_gap=0.5 s` có vận tốc bánh bằng 0. Count tương đối
được đặt lại khi timestamp MCU giảm (khởi động lại). Không thể khôi phục quãng
đường xe đi trong thời gian mất gói.

| Topic công bố | Điều kiện | Nội dung |
| --- | --- | --- |
| `/joint_states` | Gói hợp lệ | `rear_left_wheel_joint`, `rear_right_wheel_joint`: position và velocity rad, rad/s. |
| `/imu/data` | Bit 0 và accel/gyro hữu hạn | `frame_id=imu_link`; gia tốc m/s², gyro rad/s; orientation để trạng thái **không có dữ liệu**. |
| `/imu/mag` | Bit 1 và từ kế hữu hạn | `frame_id=imu_link`; bridge đổi µT sang tesla. |
| `/imu/temperature` | Bit 0 và nhiệt độ hữu hạn | Nhiệt độ °C. |

`ackermann_odometry_cpp` ghép `/imu/data` với `/joint_states` theo timestamp và
hợp nhất `gz` với yaw rate từ encoder. Nếu IMU thiếu/sai timestamp, nó dùng
encoder. `gyro_weight=0.8` hiện là giá trị khởi tạo **chưa hiệu chỉnh trên xe**.
Bridge không tính `/odom`, không phát TF và không gửi lệnh về ESP32. Chỉ một
node odometry được phát `odom → base_footprint`.

## 4. Chạy trên Pi và kiểm tra lần đầu

Trong container ROS 2 Humble đã thấy thiết bị USB:

```bash
source /opt/ros/humble/setup.bash
cd /home/rosdev/ros2_ws
colcon build --packages-select ackermann_mcu_bridge ackermann_odometry_cpp
source install/setup.bash
ls -l /dev/serial/by-id/ /dev/ttyACM* /dev/ttyUSB* 2>/dev/null
ros2 run ackermann_mcu_bridge mcu_bridge --ros-args \
  -p port:=/dev/ttyACM0 -p baud_rate:=460800 -p counts_per_revolution:=27000
```

Dùng `/dev/serial/by-id/...` thay `/dev/ttyACM0` nếu có để tên cổng không đổi
sau khi cắm lại. Cho container quyền truy cập thiết bị USB; bridge sẽ báo lỗi
mở cổng nếu thiếu quyền. Mở terminal khác để xem dữ liệu:

```bash
ros2 topic echo --once /joint_states
ros2 topic echo --once /imu/data
ros2 topic echo --once /imu/mag
ros2 topic hz /joint_states
```

Kiểm tra thủ công trước khi chạy xe: đứng yên thì count/gyro gần ổn định; đẩy
xe tiến thì **cả hai count tăng**; quay trái thì `gz` dương. Nếu không đúng,
sửa dấu/trục trên ESP32 rồi mới tinh chỉnh odometry. Chưa thêm bridge vào
`ackermann_bringup` vì firmware chưa phát gói v1; chạy bridge riêng trong lúc
phát triển. Driver RPLIDAR phát `/scan` với `frame_id=laser` là luồng riêng.

## Tài liệu tham chiếu

- [ESP-IDF `esp_timer_get_time()`](https://docs.espressif.com/projects/esp-idf/en/release-v5.3/esp32s3/api-reference/system/esp_timer.html): thời gian micro giây từ khi khởi động.
- [TDK ICM-20948](https://product.tdk.com/en/search/sensor/mortion-inertial/imu/info?part_no=ICM-20948): thông số IMU.
- [Slamtec ROS 2 driver](https://github.com/Slamtec/sllidar_ros2): driver LiDAR độc lập với MCU.
