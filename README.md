# Roach — 监督学习系统

通过分析使用者心率，判断其学习不专注时，在手表里弹出蟑螂模型（舵机驱动），并在 OLED 屏幕上显示蟑螂警告，督促使用者认真学习。

## 硬件

| 组件 | 说明 |
|------|------|
| ESP32 DevKit-C | 主控 |
| MAX30102 | 心率 / 血氧传感器（I2C） |
| SSD1306 OLED | 128×64 显示屏（I2C） |
| SG90 舵机 | 驱动「蟑螂」弹出机构 |

### 接线（DevKit-C）

| 信号 | GPIO |
|------|------|
| OLED SDA + MAX30102 SDA | GPIO4 |
| OLED SCL + MAX30102 SCL | GPIO5 |
| 舵机信号线 | GPIO13 |

> 舵机请使用外部 5V 供电，并与 ESP32 共地。勿从 ESP32 3.3V 取电。

## 软件依赖（Arduino IDE）

在 **工具 → 管理库** 中安装：

- `Adafruit GFX Library`
- `Adafruit SSD1306`
- `ESP32Servo`
- `SparkFun MAX3010x Pulse and Proximity Sensor Library`

开发板包：**esp32 by Espressif Systems**（Board: ESP32 Dev Module）

## 配置

编辑 `soap_1__2__1_.ino` 顶部的 WiFi 凭据：

```cpp
const char* WIFI_SSID     = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";
```

## 通信协议

ESP32 作为 TCP 服务端，默认端口 **8080**。

- 每秒向已连接的客户端推送 JSON 心率数据：
  ```json
  {"hr":72,"ir":85000,"finger":true}
  ```
- 客户端发送任意一行命令（以 `\n` 结尾）即可触发警报：舵机弹出 + OLED 显示 ALERT。

## 工作流程

1. ESP32 连接 WiFi，启动 TCP 服务
2. MAX30102 持续采集心率，OLED 显示实时数据
3. 上位机（PC / 手机端）根据心率判断专注度
4. 检测到不专注时，通过 TCP 发送触发命令
5. 舵机弹出蟑螂模型，OLED 显示警告动画，持续约 10 秒后恢复

## 固件版本

当前构建标识：`v3.5-servo-fix`
