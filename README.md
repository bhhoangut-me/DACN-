# ROBOT DACN — Robot dò line và tránh vật cản trên ESP32
<video controls src="test.mp4" title="Title"></video>
![ESP-IDF](https://img.shields.io/badge/ESP--IDF-C-E7352C)
![MCU](https://img.shields.io/badge/MCU-ESP32-000000)
![RTOS](https://img.shields.io/badge/FreeRTOS-dual--core-2E7D32)
![Control](https://img.shields.io/badge/Control-Lyapunov%20%2B%20PI%2BFF-1565C0)

Đây là firmware cho robot tự hành ba bánh (một bánh lái trước, hai bánh dẫn động sau qua vi sai). Robot bám theo line đen trên sa bàn trắng ở tốc độ tối đa khoảng **2 m/s**. Robot dùng cảm biến laser **VL53L0X** để phát hiện vật cản, tự chọn nhánh đi tại **ngã ba chữ Y** và dừng tại đích với sai số mục tiêu **±5 mm**.

Firmware viết bằng **C trên ESP-IDF** và chạy **FreeRTOS hai nhân**. Bộ điều khiển gồm hai tầng: vòng ngoài là **bộ điều khiển phi tuyến Lyapunov** bám quỹ đạo, vòng trong là **bộ điều khiển PI + feedforward** giữ vận tốc động cơ. ESP32 phát Wi-Fi SoftAP và có **web dashboard** để chỉnh tham số trực tiếp, lái tay như xe RC, ghi dữ liệu 100 Hz, vẽ đồ thị và **nạp firmware qua OTA**.

> Đồ án thiết kế hệ thống cơ điện tử, **ME4071 – Đề tài 3**, Trường Đại học Bách khoa – ĐHQG TP.HCM, học kỳ 261 (2026–2027).

---

## Mục lục

1. [Bài toán](#bài-toán)
2. [Phần cứng](#phần-cứng)
3. [Sơ đồ chân ESP32](#sơ-đồ-chân-esp32)
4. [Kiến trúc firmware](#kiến-trúc-firmware)
5. [Thuật toán điều khiển](#thuật-toán-điều-khiển)
6. [Phát hiện vật cản và chọn nhánh](#phát-hiện-vật-cản-và-chọn-nhánh)
7. [Web dashboard](#web-dashboard)
8. [Cấu trúc thư mục](#cấu-trúc-thư-mục)
9. [Build và nạp firmware](#build-và-nạp-firmware)
10. [Hướng dẫn vận hành](#hướng-dẫn-vận-hành)
11. [Tham số cấu hình chính](#tham-số-cấu-hình-chính)
12. [Nhóm thực hiện](#nhóm-thực-hiện)

---

## Bài toán

| Yêu cầu | Giá trị |
|---|---|
| Sa bàn | Nền trắng, line đen rộng 26 mm |
| Bán kính cong nhỏ nhất | 500 mm. Quỹ đạo gồm đoạn thẳng, cua R500, ngã ba chữ Y, cua R800 và đoạn thẳng về đích |
| Vận tốc | 0,1 – 2,0 m/s |
| Sai số bám line | ±16 mm so với tâm cảm biến |
| Sai số dừng tại đích | ±5 mm |
| Vật cản | Trụ trắng Ø50 × 200 mm, đặt trên nhánh gần (cách khoảng 500 mm) hoặc nhánh xa (cách khoảng 1500 mm) |
| Nhiệm vụ | Phát hiện nhánh có vật cản, rẽ vào nhánh còn lại và dừng đúng vạch đích |

## Phần cứng

| Khối | Linh kiện | Ghi chú |
|---|---|---|
| Vi điều khiển | ESP32-WROOM-32E | Hai nhân 240 MHz, flash 4 MB |
| Động cơ dẫn động | JGB37-3530 24 V, có encoder | Truyền qua vi sai tỉ số 2,5. Bánh xe Ø80 mm |
| Driver động cơ | DRV8871 (cầu H), qua mạch cách ly opto | PWM 20 kHz, 8 bit. Logic PWM đảo do opto |
| Encoder | Hai kênh A/B, giải mã x4 | 1000 xung/vòng bánh. Đọc bằng ngắt GPIO và bảng tra quadrature |
| Servo lái | JX PDI-1181MG (servo số) | PWM 300 Hz. Góc lái 90° ± 45° |
| Cảm biến line | 8 × TCRT5000 + mux HEF4051B | Đọc một kênh ADC1 (GPIO36). Các mắt đặt cách nhau 8 mm, từ −28 đến +28 mm |
| Cảm biến vật cản | VL53L0X (ToF laser) | I²C 400 kHz. Offset hiệu chuẩn −56 mm |
| Nguồn | Pin LiPo 3S 2200 mAh | Buck 3,3 V và 5 V. Boost 24 V cho động cơ |

## Sơ đồ chân ESP32

Lấy từ `config/pin_config.h`:

| Chức năng | GPIO | Ghi chú |
|---|---|---|
| Mux select S0 / S1 / S2 | 17 / 18 / 19 | Chọn kênh HEF4051B |
| Mux output Z (ADC) | 36 | ADC1_CH0 (SENSOR_VP) |
| Encoder A / B | 34 / 35 | Chân chỉ vào (input-only) |
| PWM động cơ 1 / 2 | 32 / 33 | Hai ngõ vào của DRV8871 |
| Servo lái | 25 | LEDC 300 Hz |
| I²C SDA / SCL (VL53L0X) | 16 / 4 | 400 kHz |

## Kiến trúc firmware

```mermaid
flowchart LR
    subgraph Core1["Core 1"]
        CT["control_task<br/>100 Hz, ưu tiên 10"]
    end
    subgraph Core0["Core 0"]
        ST["state_task<br/>50 Hz, ưu tiên 5"]
        OT["obstacle_task<br/>50 Hz, ưu tiên 1"]
    end
    WEB["HTTP server + SoftAP<br/>Dashboard và OTA"]

    TCRT["8× TCRT5000<br/>qua HEF4051B"] --> CT
    ENC["Encoder x4"] --> CT
    CT --> LYA["Lyapunov<br/>(góc lái)"] --> SERVO["Servo"]
    CT --> PI["PI + FF<br/>(vận tốc)"] --> MOTOR["DRV8871<br/>JGB37"]
    TOF["VL53L0X"] --> OT -- "chọn nhánh trái/phải" --> CT
    ST -- "IDLE / RUN / FORK / FINISHED / MANUAL" --> CT
    WEB <--> ST
    CT -- "log 100 Hz" --> LOG["RAM log<br/>1600 mẫu"] --> WEB
```

| Task | Core | Chu kỳ | Nhiệm vụ |
|---|---|---|---|
| `control_task` | 1 | 10 ms | Đọc 8 mắt line và encoder, chạy bộ điều khiển Lyapunov và PI+FF, ghi mẫu dữ liệu |
| `state_task` | 0 | 20 ms | Máy trạng thái (`IDLE`, `LINE_FOLLOWING`, `FORK_HANDLING`, `FINISHED`, `MANUAL`), giới hạn thời gian chạy, phanh |
| `obstacle_task` | 0 | 20 ms | Đọc VL53L0X trong cửa sổ theo encoder, lọc nhiễu, đặt cờ chọn nhánh |

Vòng điều khiển 100 Hz chạy riêng trên Core 1 với độ ưu tiên cao nhất. Wi-Fi, HTTP và cảm biến I²C chạy trên Core 0, nên không làm lệch chu kỳ lấy mẫu của vòng điều khiển.

## Thuật toán điều khiển

### Vòng ngoài: bộ điều khiển bám quỹ đạo Lyapunov

Mô hình sai số trong hệ tọa độ gắn thân xe, với $e_2$ là sai số ngang và $e_3$ là sai số hướng:

$$
\dot e_2 = v_d \sin e_3 - \omega (l_2 + e_2), \qquad \dot e_3 = \omega_d - \omega
$$

Hàm Lyapunov $V = \tfrac12 (e_1^2 + e_2^2) + \dfrac{1-\cos e_3}{k_2}$ cho luật điều khiển:

$$
\omega = \omega_d + k_2 v_d e_2 + k_3 \sin e_3
$$

Từ $\omega$, firmware tính ra góc lái servo. Ngoài luật cơ bản, firmware còn xử lý thêm:

- **Ước lượng $e_2$** bằng trung bình có trọng số của 8 mắt đã chuẩn hóa về thang 0–1000, có cắt nhiễu nền. **$\dot e_2$** được lọc thông thấp.
- **Chia quỹ đạo thành nhiều phân đoạn theo xung encoder.** Mỗi phân đoạn (thẳng, R500, ngã ba với R800, thẳng cuối) dùng bộ hệ số riêng ($k_2$ boost, $k_3$ gain).
- **Bù góc lái nền trong cua R500**, kèm tích phân tự học chậm để thích nghi theo mức pin và độ bám mặt sân.
- **Đồng bộ vị trí tại hai điểm** (cửa cua R500 và ngã ba) để bù sai lệch vị trí đặt xe và trượt bánh lúc khởi hành.
- **Che mắt tại ngã ba** trên đoạn 240 mm để ép xe vào đúng nhánh đã chọn.

### Vòng trong: điều khiển vận tốc PI + feedforward

- Vận tốc đặt thay đổi theo phân đoạn (giảm tốc trước khi vào cua, tăng tốc khi ra cua): **2,10 m/s** trên đoạn thẳng, **0,90 m/s** trong cua R500, **0,85 m/s** trong cua R800, **0,50 m/s** ở đoạn cuối.
- Bộ tạo dốc gia tốc: 2,0 m/s² trên đoạn thẳng, 0,75 m/s² trong cua để bánh lái trước không mất bám.
- PI với $K_p = 0{,}2089$, $K_i = 1{,}4412$, cộng thêm feedforward theo vận tốc.
- **Phanh chính xác tại đích:** khi qua mốc encoder 25000 mà cả 8 mắt đều thấy trắng, xe phanh ngay bằng active plugging rồi hard brake 180 ms, để đạt sai số dừng mục tiêu ±5 mm.

### Bảo vệ

- Mất line quá 150 ms trên đoạn thẳng đầu thì dừng an toàn. Trong cua, xe có tối đa 950 ms để bắt lại line.
- Giới hạn thời gian chạy (`maxRunTimeSec`).

## Phát hiện vật cản và chọn nhánh

- VL53L0X **chỉ bật trong cửa sổ encoder 5500–7800 xung**, tương ứng khoảng 1,38–1,96 m tính từ vạch xuất phát, tức vùng nhìn thấy vật cản trên nhánh gần.
- Một mẫu đo được coi là hợp lệ khi nằm trong khoảng **320–750 mm**. Firmware chỉ chấp nhận có vật cản khi có **ít nhất 2 mẫu hợp lệ liên tiếp** và hai mẫu liền nhau lệch nhau không quá 120 mm.
- Bài toán được rút về **quyết định nhị phân**:
  - Thấy vật cản ở nhánh gần thì rẽ **trái**.
  - Không thấy thì vật cản đang ở nhánh xa, rẽ **phải** (mặc định).

## Web dashboard

ESP32 phát SoftAP **`Robot_DACN_Test`** (mật khẩu mặc định `12345678`). Kết nối vào mạng này rồi mở **http://192.168.4.1**.

| Tính năng | Mô tả |
|---|---|
| AUTO / MANUAL | Chuyển giữa chế độ dò line tự động và chế độ lái tay như xe RC |
| START / STOP | Chạy xe và bắt đầu ghi dữ liệu 100 Hz |
| Zero tâm line | Hiệu chuẩn điểm 0 cho $e_2$ |
| Chỉnh tham số | Chỉnh vận tốc từng phân đoạn, hệ số Lyapunov, ngưỡng vật cản, cửa sổ ToF… rồi ghi xuống ESP32 mà không cần nạp lại firmware |
| Lái tay RC | Nút 8 hướng, phanh, 4 cấp số (PWM 70 / 115 / 180 / 255), căn servo về 90°, reset encoder để đo mốc trên sa bàn |
| Telemetry | Hiển thị theo thời gian thực vận tốc, góc lái, $e_2$, $e_3$, khoảng cách ToF, số xung encoder, trạng thái |
| Data logger | Tối đa 1600 mẫu (16 s). Xuất file `.txt`, vẽ 7 đồ thị, tải PNG gộp hoặc từng ảnh riêng |
| OTA | Tải file `.bin` lên để nạp firmware qua Wi-Fi |

**HTTP endpoint:**

| Endpoint | Phương thức | Chức năng |
|---|---|---|
| `/` | GET | Trang dashboard |
| `/data` | GET | Dữ liệu telemetry |
| `/toggle` | GET | START / STOP |
| `/zero` | GET | Zero tâm line |
| `/set` | GET | Cập nhật tham số |
| `/mode` | GET | Chuyển AUTO / MANUAL |
| `/manual` | GET | Gửi lệnh lái tay (PWM, góc servo, phanh) |
| `/reset_enc` | GET | Đặt lại encoder về 0 |
| `/export.txt` | GET | Tải dữ liệu thực nghiệm |
| `/ota` | POST | Nạp firmware |

## Cấu trúc thư mục

```
DACN/
├── CMakeLists.txt          # Project ESP-IDF
├── partitions.csv          # Bảng phân vùng: nvs, otadata, ota_0, ota_1 (mỗi slot 1,875 MB)
├── sdkconfig.defaults      # Flash 4 MB, bảng phân vùng tùy chỉnh, FreeRTOS 1000 Hz
├── main/
│   └── main.c              # app_main: khởi tạo driver, bộ điều khiển, Wi-Fi và các task
├── config/
│   ├── pin_config.*        # Sơ đồ chân, bảng kênh mux
│   └── robot_config.*      # Thông số cơ khí, mốc encoder theo phân đoạn, ngưỡng, data logger
├── drivers/
│   ├── jgb37_motor.*       # PWM động cơ qua DRV8871 (LEDC 20 kHz)
│   ├── jgb37_encoder.*     # Giải mã quadrature x4, tính vận tốc và quãng đường
│   ├── servo.*             # Servo lái (LEDC 300 Hz)
│   ├── tctr5000.*          # Quét 8 mắt qua HEF4051B và ADC oneshot
│   └── vl53l0x.*           # Driver I²C cho VL53L0X
├── control/
│   ├── lyapunov.*          # Bộ điều khiển bám line Lyapunov nhiều phân đoạn, xử lý ngã ba, dừng đích
│   └── pid.*               # PI + feedforward vận tốc, tạo dốc gia tốc
├── task/
│   ├── control_task.*      # 100 Hz, Core 1
│   ├── state_task.*        # Máy trạng thái, 50 Hz, Core 0
│   └── obstacle_task.*     # VL53L0X, 50 Hz, Core 0
├── communicate/
│   ├── wifi.*              # SoftAP WPA/WPA2
│   └── web_server.*        # esp_http_server: các endpoint và OTA
└── web/
    └── dashboard.*         # Giao diện HTML/JS nhúng trong firmware
```

## Build và nạp firmware

Yêu cầu: **ESP-IDF v5.x** (dùng `esp_adc/adc_oneshot`, `esp_http_server`, `app_update`).

```bash
git clone https://github.com/bhhoangut-me/DACN-.git
cd DACN-
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor      # Thay COMx bằng cổng thực tế
```

Từ lần thứ hai trở đi, bạn có thể nạp qua Wi-Fi: build ra `build/<tên project>.bin`, mở dashboard rồi chọn **NẠP CODE OTA (.BIN)**. Firmware được ghi luân phiên vào `ota_0` và `ota_1`.

## Hướng dẫn vận hành

1. Bật nguồn và kết nối vào Wi-Fi `Robot_DACN_Test`. Mở `http://192.168.4.1`.
2. Đặt xe lên vạch xuất phát, line nằm giữa thanh cảm biến. Bấm **ZERO TÂM LINE**.
3. Kiểm tra hoặc chỉnh tham số, sau đó bấm **LƯU & CẬP NHẬT BỘ SỐ XUỐNG ESP32**.
4. Bấm **START**. Xe tự chạy, tự chọn nhánh tại ngã ba và dừng tại đích.
5. Sau lượt chạy, bấm **XEM 7 ĐỒ THỊ** để phân tích, hoặc tải `export.txt` để xử lý bằng MATLAB/Python.

Cột dữ liệu trong file log: `time_ms`, `enc_x4`, `speed_m/s`, `ADC M1..M8`, `servo_deg`, `e2_mm`, `e3_rad`, `dist_mm`.

## Tham số cấu hình chính

Các giá trị mặc định nằm trong `config/robot_config.h` và `config/robot_config.c`. Phần lớn chỉnh được trên dashboard.

| Nhóm | Tham số | Mặc định |
|---|---|---|
| Hình học | Đường kính bánh / chiều dài cơ sở / khoảng cách tới thanh cảm biến | 80 / 225 / 110 mm |
| Encoder | Xung mỗi vòng bánh | 1000 |
| Vận tốc | Đoạn thẳng / R500 / R800 / đoạn cuối | 2,10 / 0,90 / 0,85 / 0,50 m/s |
| PI động cơ | $K_p$ / $K_i$ | 0,2089 / 1,4412 |
| Lyapunov | Giới hạn góc lái servo | ±45° |
| ToF | Cửa sổ quét (xung encoder) / dải hợp lệ | 5500–7800 / 320–750 mm |
| Bảo vệ | Mất line trên đoạn thẳng / trong cua | 150 / 950 ms |
| Logger | Số mẫu tối đa | 1600 (16 s ở 100 Hz) |

> Các mốc encoder của từng phân đoạn (`ENC_*` trong `robot_config.h`) được hiệu chỉnh theo sa bàn thi. Nếu chạy trên sa bàn khác, dùng chế độ **MANUAL** cùng nút **RESET XUNG ENCODER** để đo lại các mốc.

## Nhóm thực hiện

**Giảng viên hướng dẫn:** PGS. TS. Nguyễn Tấn Tiến

| Thành viên |
|---|
| Đoàn Trần Phương Đông |
| Đặng Văn Đức |
| Bùi Huy Hoàng |
| Đỗ Lê Anh Khoa |
