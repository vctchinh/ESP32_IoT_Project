# ESP32 – Sơ đồ phân bổ chân linh kiện

## 1. Bảng kết nối GPIO

| Linh kiện | Chân linh kiện | Chân ESP32 | Điện áp cấp |
|---|---|---:|---:|
| Servo | Signal | D18 | 5V |
| Ultrasonic (HC-SR04) | TRIG | D16 | 5V |
| Ultrasonic (HC-SR04) | ECHO | D17* | 5V |
| MQ135 | AO | D34* | 5V |
| Cảm biến âm thanh | AO | D35 | 5V |
| LED | Anode (+), qua điện trở 220–330 Ω | D26 | 3.3V |
| Buzzer | Signal (+) | D25 | 5V |
| Relay module | IN | D27 | 5V |

## 2. Lưu ý kỹ thuật

- **Nguồn:** Các module Servo, HC-SR04, MQ135, cảm biến âm thanh, Buzzer và Relay sử dụng nguồn 5V; LED sử dụng mức 3.3V.
- **Chung GND:** Nối GND của các module và nguồn ngoài với GND ESP32.
- **Bảo vệ GPIO:** GPIO ESP32 chỉ chịu mức logic tối đa khoảng 3.3V. Tín hiệu ECHO của HC-SR04 và đầu ra AO của MQ135 có thể vượt 3.3V khi module cấp 5V; cần kiểm tra và dùng mạch chia áp trước khi nối vào ESP32.
- **Nguồn Servo:** Nên dùng nguồn 5V riêng đủ dòng; nối chung GND với ESP32.
- **Relay:** Dùng module relay có mạch driver và tương thích tín hiệu điều khiển 3.3V từ ESP32.

## 3. Khai báo chân trong Arduino IDE

```cpp
#define SERVO_PIN   18
#define TRIG_PIN    16
#define ECHO_PIN    17
#define MQ135_PIN   34
#define SOUND_PIN   35
#define LED_PIN     26
#define BUZZER_PIN  25
#define RELAY_PIN   27
```

> *D34 và D35 là chân input-only, phù hợp để đọc tín hiệu analog. Dấu `*` nhắc kiểm tra mức điện áp tín hiệu trước khi kết nối.*
