# ESP32-CAM 航模黑匣子（图像 + 六轴姿态同步记录仪）

[![Platform](https://img.shields.io/badge/Hardware-ESP32--CAM%20%2B%20MPU6050-2b5b84?style=flat-square)](./esp32_blackbox/esp32_blackbox.ino)
[![Build](https://img.shields.io/badge/Build-PlatformIO%20%7C%20Arduino_IDE-00979d?style=flat-square)](./platformio.ini)
[![Python](https://img.shields.io/badge/HUD_Composer-Python%20%2B%20OpenCV-3776ab?style=flat-square)](./tools/compose_blackbox_video.py)
[![License: MIT](https://img.shields.io/badge/License-MIT-3f4a36?style=flat-square)](./LICENSE)

专为固定翼 / 航模试飞与炸机复盘设计的轻量化黑匣子工程：支持 **PlatformIO** 与 **Arduino IDE** 双环境零第三方库直接编译，双核同步记录第一视角 JPEG 序列帧与 50Hz 六轴姿态数据，并配套 Python 上位机脚本一键合成带人工地平线 HUD 与过载曲线的复盘 MP4 视频。  
*A lightweight RC aircraft flight blackbox built on ESP32-CAM + MPU6050 (zero third-party firmware dependencies), paired with a Python HUD video composer that overlays an artificial horizon, attitude telemetry, and G-load curve onto flight footage.*

---

## 1. 工程目录结构

```text
esp32-cam-flight-blackbox/
├── platformio.ini                     # PlatformIO 配置（指向 esp32_blackbox 目录）
├── README.md                          # 说明文档
├── LICENSE                            # MIT 开源协议
├── esp32_blackbox/
│   └── esp32_blackbox.ino             # 完整双核固件（Arduino IDE / PlatformIO 共用）
└── tools/
    ├── requirements.txt               # Python 后期脚本依赖
    └── compose_blackbox_video.py      # 序列帧 + CSV -> 带人工地平线 HUD 的 MP4 合成脚本
```

---

## 2. 硬件接线规范（红线勿改）

### 2.1 MPU6050 (GY-521) 接线
| GY-521 引脚 | ESP32-CAM 引脚 | 说明 |
| :--- | :--- | :--- |
| **VCC** | `3V3` | 3.3V 供电 |
| **GND** | `GND` | 共地 |
| **SDA** | `GPIO 13` | I2C 数据线（1-bit SD 模式下空闲） |
| **SCL** | `GPIO 4` | I2C 时钟线（通信时板载白灯微亮属正常，固件绝不将其作为补光灯拉高） |
| XDA / XCL / AD0 / INT | 悬空 | 默认 I2C 地址 `0x68` |

### 2.2 供电与禁忌引脚
- **独立供电**：外部 `5V / 3A UBEC` 接 ESP32-CAM 的 **`5V`** 引脚（切勿接 `VCC` 脚），并在 `5V` 与 `GND` 之间并联 `470µF ~ 1000µF` 电解电容。
- **禁忌引脚**：**严禁使用 `GPIO 12`**（Strapping Pin，接 I2C 上拉会导致 Flash 电压异常无法启动）。
- **TF 卡**：≤32GB Class 10，格式化为 **FAT32**。固件强制以 `SD_MMC.begin("/sdcard", true)`（1-bit 模式，仅占用 GPIO 2/14/15）挂载。

---

## 3. 依赖库与编译烧录

### 固件依赖（零外部库！）
- 本固件全部基于 `arduino-espressif32` 官方内置库（`esp_camera.h`、`SD_MMC.h`、`Wire.h`、`WiFi.h`）。
- **MPU6050** 采用内置 `Wire.h` 直读寄存器驱动，原因：
  1. 零第三方库版本冲突，Arduino IDE / PlatformIO 开箱即编；
  2. 精准配置硬件低通滤波（`DLPF = 42Hz`，有效抑制航模螺旋桨高频振动）；
  3. 默认量程设为 **`±8g` / `±1000°/s`**，避免航模大过载转弯或重着陆时加速度计饱和截断。

### 方式 A：PlatformIO (VS Code)
1. 用 VS Code 打开 `esp32-cam-flight-blackbox` 文件夹。
2. 插上 `ESP32-CAM-MB` 底板，点击底部状态栏 **Upload** 即可自动编译烧录。

### 方式 B：Arduino IDE
1. 在开发板管理器中安装 **esp32 by Espressif Systems**（推荐 2.0.14 ~ 3.x）。
2. 直接打开 `esp32_blackbox/esp32_blackbox.ino`。
3. 工具菜单选择：
   - **开发板**：`AI Thinker ESP32-CAM`
   - **PSRAM**：`Enabled`
   - **Partition Scheme**：`Huge APP (3MB No OTA/1MB SPIFFS)`
4. 点击上传。

---

## 4. 机载指示灯说明（背面红灯 GPIO 33）

| 背面红灯状态 | 含义 |
| :--- | :--- |
| **常亮（约 1 秒）** | 上电初始化 + MPU6050 静止陀螺仪零偏校准（此时请保持飞机静止） |
| **规律慢闪（每 0.5 秒闪 1 次）** | 正常录像 + 姿态记录中 |
| **快速连闪（每 0.1 秒闪 1 次）** | 初始化失败（未插 TF 卡 / TF 卡非 FAT32 / 摄像头排线松动 / MPU6050 未检测到） |

---

## 5. TF 卡数据格式

每次上电自动递增创建目录（`/flight_001/`、`/flight_002/` ...）：
- `/flight_001/00001234.jpg`：以开机毫秒数 8 位补零命名的序列帧 JPEG。
- `/flight_001/telemetry.csv`：每 1.5 秒强制 `flush()` 落盘，字段如下：
  ```csv
  timestamp_ms,ax,ay,az,gx,gy,gz,roll,pitch,yaw,img_file
  ```
  - `ax, ay, az`：三轴加速度（单位 `g`）
  - `gx, gy, gz`：三轴角速度（单位 `deg/s`）
  - `roll, pitch, yaw`：互补滤波解算姿态角（单位 `deg`）
  - `img_file`：该时刻同步保存的 JPEG 文件名（无新帧的中间 50Hz 采样行为空）

---

## 6. 电脑端后期合成 MP4 复盘视频

1. 安装 Python 依赖：
   ```bash
   pip install -r tools/requirements.txt
   ```
2. 把 TF 卡里的某次飞行目录（如 `E:\flight_001`）传入合成脚本：
   ```bash
   python tools/compose_blackbox_video.py E:\flight_001 -o flight_001_hud.mp4
   ```
3. 脚本会自动读取 `telemetry.csv` 和所有序列帧，按真实时间戳计算帧率（或支持 `--fps 10` 指定输出帧率），在画面中央叠加**人工地平线（Roll/Pitch 指示器）**、左上角叠加**飞行时间与姿态数值**、右下角叠加**实时合过载 G 值曲线条与峰值标记**，并输出标准 `MP4` 视频。

---

## 开源协议 · License

本项目基于 [MIT License](./LICENSE) 开源。
