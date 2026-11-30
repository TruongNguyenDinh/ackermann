# ESP32-S3-N16R8 Robot Firmware

Firmware for the DIY NOW ESP32-S3-N16R8 board shown by the owner. It reads the
two rear quadrature encoders and ICM-20948, receives wheel/steering commands
from the Raspberry Pi over UART, and sends protocol-v1 telemetry back. It is
separate from the ROS package build.

## Wiring

The numbers below are **ESP32-S3 GPIO numbers**, not header position numbers.
Board labels and GPIO availability vary across N16R8 carrier boards; check the
silkscreen before wiring.

| Signal | ESP32-S3 GPIO |
| --- | ---: |
| Steering servo signal | 41 |
| Motor 1 direction / PWM | 5 / 4 |
| Motor 2 direction / PWM | 7 / 6 |
| Left encoder A / B | 18 / 17 |
| Right encoder A / B | 16 / 15 |
| ICM-20948 SCL / SDA | 9 / 8 |
| ICM-20948 nCS | 1 |
| Pi UART RX / TX | 10 / 11 |

Connect ESP32 GPIO10 (RX) to Pi GPIO14 (TXD), and GPIO11 (TX) to Pi GPIO15
(RXD). Join the grounds. The standalone ASCII test sketch uses 115200 baud;
the production binary bridge uses 460800 baud to match the ROS node. UART is 3.3 V logic; do not connect 5 V UART signals.
AD0 is grounded, selecting I2C address `0x68`. Firmware leaves nCS as an input
with pull-up for I2C mode. Do not connect the motor or servo supply to an ESP32 GPIO; connect the
driver/servo signal ground to the MCU ground.

The encoder ISR counts both transitions on channel A (X2); channel B determines
direction. The configured scale is 27,000 counts per wheel revolution. Verify
that both counts increase when the robot is pushed forward; change
`kLeftEncoderSign` or `kRightEncoderSign` in `ackermann_esp32s3/robot_config.h` if needed.

Motor output is open loop: duty is proportional to the commanded wheel speed
(20 rad/s = `kMotorPwmLimit`). Nav2's 0.26 m/s limit is only about 16% duty,
which may not overcome friction. With the wheels off the ground, raise the USB
test speed (`v,0`) until the wheels just start turning, then set `kMotorPwmMin`
(default `0`) slightly below that duty in `ackermann_esp32s3/robot_config.h`.

## Nạp bằng Arduino IDE

Mở `ackermann_esp32s3/ackermann_esp32s3.ino`. Khi copy sang máy khác,
copy **cả thư mục `ackermann_esp32s3`** (5 file). Arduino IDE tự biên dịch
`robot_firmware.cpp` chứa `setup()` / `loop()` và `protocol_v1.cpp`.
Chỉnh chân, dấu encoder và thông số servo tại tab `robot_config.h`.
PlatformIO cũng build chính thư mục này (`src_dir` trong `platformio.ini`),
nên chỉ có một bản mã nguồn firmware.

1. Trong Preferences → Additional Boards Manager URLs, thêm:
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`.
2. Boards Manager: dùng **esp32 by Espressif Systems 2.0.17** hoặc
   **3.3.11**. Mã PWM tự chọn API theo phiên bản core.
3. Không cần cài thư viện IMU hoặc servo riêng. Firmware đọc thanh ghi ICM-20948 bằng `Wire` và phát xung servo bằng LEDC.
   Nhánh core 2 đã build bằng PlatformIO; core 3 đã Verify bằng Arduino CLI 3.3.11.
4. Trong Tools, chọn:

| Thiết lập | Giá trị |
| --- | --- |
| Board | ESP32S3 Dev Module |
| Flash Size | 16MB (128Mb) |
| Flash Mode | QIO 80MHz |
| PSRAM | OPI PSRAM |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |
| USB CDC On Boot | Enabled |
| USB Mode | Hardware CDC and JTAG |
| Upload Mode | UART0 / Hardware CDC |
| Upload Speed | 115200 |
| Port | Cổng của ESP32, ví dụ `/dev/ttyACM0` |

Board DIY NOW ESP32-S3-N16R8 dùng GPIO thật; chọn ESP32S3 Dev Module,
không chọn Arduino Nano ESP32 chỉ vì board có hình dạng Nano.

Nhấn **Verify**, sau đó **Upload**. Đóng serial monitor của PlatformIO trước
khi nạp. Nếu cần vào bootloader: giữ BOOT, nhấn/thả RESET, rồi thả BOOT.
Sau khi nạp, mở Serial Monitor ở **115200 baud**, nhấn RESET; log trạng thái
xuất hiện mỗi giây. Giữ xe đứng yên khi hiệu chuẩn gyro 200 mẫu.

Arduino IDE không đọc `platformio.ini`, vì vậy tùy chọn `--no-stub` đã dùng
trước đó không tự áp dụng. Nếu lỗi flash stub cũ xuất hiện lại, lưu log lỗi
để xử lý cách upload; chuyển IDE không tự khắc phục lỗi này.

Giao thức Pi vẫn là UART RX=GPIO10 / TX=GPIO11, 460800 baud,
COBS + CRC protocol v1. Topic ROS và cấu hình Pi không cần đổi do đổi IDE.
Việc chuyển sketch không tự sửa lỗi IMU chưa trả dữ liệu; xem trạng thái
`IMU=not detected` / `gyro=calibrating` trong Serial Monitor.

Tài liệu: [cài ESP32 trong Arduino IDE](https://docs.espressif.com/projects/arduino-esp32/en/latest/installing.html),
[cấu trúc sketch Arduino](https://docs.arduino.cc/arduino-cli/sketch-specification/).

## Build and flash with PlatformIO

Install PlatformIO Core or the PlatformIO VS Code extension, then run from this
directory:

```bash
pio run
pio run -t upload
pio device monitor -b 115200
```

Select the serial port explicitly if more than one device is attached:

```bash
pio run -t upload --upload-port /dev/ttyACM0
pio device monitor -b 115200 --port /dev/ttyACM0
```

USB serial supports diagnostics and explicit bench-test commands. The monitor prints MCU/IMU/gyro/command status
once per second while connected. The Pi data link is `Serial1` with RX=GPIO10 and TX=GPIO11 at
460800 baud; never print text to that UART. Protocol implementation is in
`ackermann_esp32s3/protocol_v1.cpp` and matches `ackermann_mcu_bridge/README.md`.

## Control behavior and calibration

- Servo signal is GPIO41 on LEDC channel 0. On esp32 core 2.x the motors'
  `analogWrite()` uses channels 7 and 6, so the servo must not use those.
- If the IMU fails 10 reads in a row (0.1 s), the firmware re-initializes it
  once per second and keeps the earlier gyro calibration, so the car keeps
  driving; only `/imu/data` pauses.
- Telemetry is sent at 100 Hz. Pi wheel commands contain left/right wheel
  angular speed in rad/s; firmware linearly maps `±20 rad/s` to a conservative
  PWM limit of 800/1023. This is **open-loop** drive output, not measured wheel
  speed control. Tune `kMaxWheelSpeedRadS`, `kMotorPwmLimit`, and motor direction
  signs only after measuring the real motor/driver response.
- Servo pulses use the supplied calibration: left `1950 µs`, center `1575 µs`,
  right `1200 µs`. Pi sends center steering in radians, with positive meaning
  left and a limit of ±15°. Firmware maps positive-left to 1950 µs and
  negative-right to 1200 µs. In the supplied equation `PWM = 1575 - 375u`,
  `u` is positive-right, so `u = -delta / 15°` for the Pi's steering sign.
- On startup, motor PWM stays at zero until 200 stationary gyro samples are
  collected. Keep the robot still and wheels lifted during initial checks. If
  the IMU is missing or gyro calibration does not complete, the motors remain
  stopped.
- Magnetometer validity is disabled by default because the motor field has not
  been calibrated. The IMU axes are sent as read; check sensor orientation
  against `imu_link` and adjust axis signs in `robot_config.h` if necessary.
- A valid drive command's watchdog (Pi default 200 ms) stops both motors when
  commands stop arriving. Invalid CRC/version/type, non-finite commands, and
  out-of-range watchdog values do not refresh it.

Before putting the wheels on the floor: verify servo center and endpoints with
the steering linkage unloaded, verify each motor's direction at low PWM, check
both encoder count signs, then test the Pi link and watchdog. Emergency stop
must be available in hardware. The motor PWM scale and motor polarity have not
been verified on the physical vehicle.

## Kiểm tra qua USB Serial Monitor

Sau khi nạp, mở Serial Monitor **115200**, chọn **Newline** hoặc **Both NL & CR**.
Gửi từng lệnh chữ thường:

| Lệnh | Dữ liệu trả về |
| --- | --- |
| `help` | Danh sách lệnh USB |
| `status` | Trạng thái IMU, hiệu chuẩn, lệnh Pi còn hạn và số gói telemetry |
| `encoders` | Count tích lũy trái/phải; quay bánh bằng tay rồi gửi lại để so sánh |
| `imu` | Mẫu IMU hợp lệ gần nhất: gia tốc m/s², gyro rad/s, nhiệt độ °C, tuổi mẫu ms |

Nếu chưa có mẫu IMU hợp lệ, `imu` báo rõ thay vì trả các số 0 giả.
Tuổi mẫu tăng liên tục nghĩa là dữ liệu đang cũ. USB đọc bản sao của mẫu đã
lấy để gửi Pi, không đọc cảm biến thêm hoặc làm mất mẫu của Pi.
Các lệnh trong bảng trên chỉ đọc trạng thái; lệnh `v,u` bên dưới điều khiển motor/servo.
UART GPIO10/11 vẫn dùng giao thức nhị phân 460800 baud như trước.

## Thử chân motor/servo qua USB trước khi nối Pi

Kê bánh khỏi mặt đất. Serial Monitor: 115200 baud, Newline.
Nhập `v,u`, cả hai trong [-1,1]. `v` dương là tiến, âm là lùi;
`v * 1.5` là vận tốc yêu cầu m/s. `u` dương quay phải, âm quay trái:
`pulse_us = round(1575 - 375*u)`. Đây là quy ước USB;
UART Pi vẫn dùng góc radian dương trái.

| Nhập | Thử |
| --- | --- |
| `0.1,0` | Hai motor tiến nhẹ, servo giữa 1575 us |
| `-0.1,0` | Hai motor lùi nhẹ |
| `0,0.5` | Chỉ servo về phải, khoảng 1388 us |
| `0,-0.5` | Chỉ servo về trái, khoảng 1763 us |
| `0.5,0.5` | Tiến yêu cầu 0.75 m/s và lái phải |
| `0,0` hoặc `stop` | Dừng motor, đưa servo về giữa |
| `pi` | Dừng thử USB, chờ lệnh mới từ UART Pi |

Mỗi lệnh chạy tối đa **1000 ms**, sau đó motor dừng và servo về giữa.
Gửi lại để chạy tiếp; `status`, `imu`, `encoders` không gia hạn lệnh chạy.
Lệnh sai không gia hạn watchdog; lệnh sai trong chế độ USB dừng motor.
Sau lệnh `v,u`, MCU giữ quyền điều khiển ở USB cho tới khi nhập `pi`
hoặc reset; gói UART điều khiển bị bỏ qua trong thời gian đó, telemetry
UART vẫn gửi bình thường. Mặc định sau reset là chế độ Pi.

Chế độ USB thử phần cứng bỏ điều kiện chờ hiệu chuẩn IMU, cho phép thử
motor/servo khi IMU lỗi. Chế độ Pi giữ điều kiện hiệu chuẩn như trước.
Encoder vẫn đếm; dùng `encoders` trước/sau khi quay từng bánh bằng tay.
Không có cảm biến góc servo nên log xung không xác nhận góc cơ khí đã đạt.

Motor hiện điều khiển PWM vòng hở: vận tốc in ra là **yêu cầu**, chưa phải
vận tốc được giữ bằng encoder. Hai bánh được tính theo Ackermann với
wheelbase 0.3187 m, track 0.3118 m, bán kính 0.063 m. Khi vượt giới hạn
20 rad/s, cả hai được giảm cùng tỷ lệ để giữ tỷ lệ tốc độ hai bánh.
Dùng thử nhỏ trước; cần hiệu chuẩn motor/đóng vòng tốc độ để đạt đúng m/s.

## IMU: đọc trực tiếp và lọc

Firmware Arduino IDE và PlatformIO đều đọc block thanh ghi ICM-20948 trực tiếp,
giống cách test I2C đã xác nhận: bắt đầu ở `ACCEL_XOUT_H` (`0x2D`), lấy accel
XYZ, gyro XYZ và nhiệt độ trong một lần đọc. Không còn phụ thuộc vào
`dataReady()` của thư viện để đặt `imu_valid`; mỗi lần đọc đủ dữ liệu và gyro đã
hiệu chuẩn thì gói tin đánh dấu IMU hợp lệ. Gói thiếu/lỗi I2C tăng `read_errors`
và được đánh dấu không hợp lệ.

Thang đo mặc định sau reset là ±2 g (`16384 LSB/g`) và ±250 độ/giây
(`131 LSB/(độ/giây)`). Nếu thay đổi thanh ghi cấu hình dải đo, phải cập nhật
các hệ số tương ứng trong firmware. Nhiệt độ dùng `raw / 333.87 + 21 °C`.
Magnetometer vẫn không hợp lệ vì chưa được đọc qua bus phụ.

Gia tốc qua bộ lọc thông thấp EMA, cấu hình bằng `kImuAccelFilterAlpha`.
Giá trị mặc định `0.20` ở telemetry 100 Hz làm giảm nhiễu nhanh; giảm alpha
để lọc mạnh hơn nhưng sẽ tăng độ trễ. Bộ lọc không loại bỏ trọng lực: khi xe
đứng yên, tổng vector gia tốc vẫn xấp xỉ `9.81 m/s²`, theo hướng đặt cảm biến.
Đây là bộ lọc tín hiệu, chưa phải bộ lọc tách gia tốc chuyển động khỏi trọng lực.

Bản firmware in `IMU diag:` qua USB Serial 115200 mỗi giây, hoặc khi nhập
`status`. `reads` đếm block đọc đủ; `read_errors` đếm lỗi I2C; `calibration`
hiển thị tiến trình lấy 200 mẫu gyro khi xe đứng yên. UART nhị phân GPIO10/11
vẫn chạy độc lập ở 460800 baud.
