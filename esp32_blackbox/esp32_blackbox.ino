/**
 * ESP32-CAM 航模黑匣子（图像 + 六轴姿态同步记录仪）
 *
 * 硬件约束：
 *  - 主板：AI-Thinker ESP32-CAM (OV2640 + 4MB PSRAM)
 *  - SD卡：强制 1-bit 模式 SD_MMC.begin("/sdcard", true) -> 占用 GPIO 2, 14, 15
 *  - MPU6050 (GY-521)：软件/硬件矩阵 I2C -> SDA = GPIO 13, SCL = GPIO 4, 地址 0x68
 *  - 严禁将 GPIO 4 当作板载闪光灯拉高控制；严禁使用 GPIO 12 (Strapping Pin)
 *  - 状态灯：背面红色 LED (GPIO 33, 低电平点亮)
 *
 * 防炸机断电损毁架构：
 *  - Core 0：50Hz 采集 MPU6050 + 互补滤波解算 Roll/Pitch/Yaw -> 线程安全 FreeRTOS Queue
 *  - Core 1：8FPS 抓取 OV2640 JPEG 序列帧（每帧独立写文件立即 close）+ 同步写入 telemetry.csv
 *  - 每 1.5 秒强制 csvFile.flush()，确保炸机断电前最后 1~2 秒数据物理落盘
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <math.h>
#include "esp_camera.h"
#include "FS.h"
#include "SD_MMC.h"

// ==================== 用户可调参数 ====================
#define IMU_SAMPLE_RATE_HZ     50       // Core 0 姿态采样率 (50~100 Hz)
#define TARGET_VIDEO_FPS       8        // 目标序列帧率 (5~10 FPS)
#define CAMERA_FRAME_SIZE      FRAMESIZE_VGA  // FRAMESIZE_VGA (640x480) 或 FRAMESIZE_SVGA (800x600)
#define CAMERA_JPEG_QUALITY    14       // JPEG 质量 (12~15，数值越小画质越高但体积越大)
#define CSV_FLUSH_INTERVAL_MS  1500     // CSV 强制刷盘周期 (1000~2000 ms)
#define IMU_QUEUE_LENGTH       256      // Core 0 -> Core 1 队列深度（约 5 秒缓冲）

// ==================== 引脚定义（严格遵守硬件红线） ====================
// I2C (MPU6050) — 绝不触碰 GPIO 12，绝不将 GPIO 4 作为闪光灯输出
#define I2C_SDA_PIN            13
#define I2C_SCL_PIN            4
#define I2C_CLOCK_HZ           400000
#define MPU6050_ADDR           0x68

// AI-Thinker ESP32-CAM 背面红色指示灯（低电平亮）
#define STATUS_LED_PIN         33

// AI-Thinker ESP32-CAM OV2640 摄像头引脚
#define PWDN_GPIO_NUM          32
#define RESET_GPIO_NUM         -1
#define XCLK_GPIO_NUM          0
#define SIOD_GPIO_NUM          26
#define SIOC_GPIO_NUM          27
#define Y9_GPIO_NUM            35
#define Y8_GPIO_NUM            34
#define Y7_GPIO_NUM            39
#define Y6_GPIO_NUM            36
#define Y5_GPIO_NUM            21
#define Y4_GPIO_NUM            19
#define Y3_GPIO_NUM            18
#define Y2_GPIO_NUM            5
#define VSYNC_GPIO_NUM         25
#define HREF_GPIO_NUM          23
#define PCLK_GPIO_NUM          22

// ==================== MPU6050 寄存器与量程换算 ====================
#define MPU_REG_SMPLRT_DIV     0x19
#define MPU_REG_CONFIG         0x1A
#define MPU_REG_GYRO_CONFIG    0x1B
#define MPU_REG_ACCEL_CONFIG   0x1C
#define MPU_REG_ACCEL_XOUT_H   0x3B
#define MPU_REG_PWR_MGMT_1     0x6B
#define MPU_REG_WHO_AM_I       0x75

// 量程：加速度 ±8g (4096 LSB/g)，陀螺仪 ±1000 deg/s (32.8 LSB/(deg/s))
static constexpr float ACCEL_LSB_PER_G   = 4096.0f;
static constexpr float GYRO_LSB_PER_DPS  = 32.8f;
static constexpr float COMP_FILTER_ALPHA = 0.98f;
static constexpr float RAD2DEG           = 57.2957795f;

// ==================== 数据结构与全局状态 ====================
struct ImuSample {
  uint32_t timestamp_ms;
  float ax, ay, az;       // 单位: g
  float gx, gy, gz;       // 单位: deg/s
  float roll, pitch, yaw; // 单位: deg
};

static QueueHandle_t g_imuQueue = nullptr;
static TaskHandle_t  g_imuTaskHandle = nullptr;

static char   g_flightDir[32] = {0};
static File   g_csvFile;
static bool   g_systemReady = false;

// 陀螺仪静止零偏
static float g_gyroBiasX = 0.0f;
static float g_gyroBiasY = 0.0f;
static float g_gyroBiasZ = 0.0f;

// 统计计数器
static uint32_t g_framesSaved = 0;
static uint32_t g_imuRowsSaved = 0;
static volatile uint32_t g_imuDropped = 0;
static uint32_t g_lastFrameMs = 0;
static uint32_t g_lastFlushMs = 0;
static uint32_t g_lastLedMs = 0;
static bool     g_ledState = false;
static ImuSample g_lastSample = {};
static bool      g_hasLastSample = false;

// ==================== 辅助函数：指示灯与致命错误 ====================
static void setStatusLed(bool on) {
  // GPIO 33 为低电平点亮
  digitalWrite(STATUS_LED_PIN, on ? LOW : HIGH);
}

static void haltWithFastBlink(const char* reason) {
  Serial.printf("[FATAL] %s\n", reason);
  while (true) {
    setStatusLed(true);
    delay(100);
    setStatusLed(false);
    delay(100);
  }
}

// ==================== MPU6050 底层 I2C 驱动 ====================
static bool mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

static bool mpuReadBytes(uint8_t startReg, uint8_t* buf, size_t len) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(startReg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  size_t got = Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)len, (uint8_t)true);
  if (got != len) {
    return false;
  }
  for (size_t i = 0; i < len; ++i) {
    buf[i] = Wire.read();
  }
  return true;
}

static bool mpuReadRaw(float& ax, float& ay, float& az,
                       float& gx, float& gy, float& gz) {
  uint8_t raw[14];
  if (!mpuReadBytes(MPU_REG_ACCEL_XOUT_H, raw, sizeof(raw))) {
    return false;
  }
  int16_t rax = (int16_t)((raw[0] << 8) | raw[1]);
  int16_t ray = (int16_t)((raw[2] << 8) | raw[3]);
  int16_t raz = (int16_t)((raw[4] << 8) | raw[5]);
  // raw[6..7] 为温度寄存器，此处略过
  int16_t rgx = (int16_t)((raw[8] << 8) | raw[9]);
  int16_t rgy = (int16_t)((raw[10] << 8) | raw[11]);
  int16_t rgz = (int16_t)((raw[12] << 8) | raw[13]);

  ax = rax / ACCEL_LSB_PER_G;
  ay = ray / ACCEL_LSB_PER_G;
  az = raz / ACCEL_LSB_PER_G;
  gx = rgx / GYRO_LSB_PER_DPS;
  gy = rgy / GYRO_LSB_PER_DPS;
  gz = rgz / GYRO_LSB_PER_DPS;
  return true;
}

static bool initMpu6050() {
  // 必须在 SD_MMC.begin(..., true) 之后再初始化 Wire(13, 4)
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_CLOCK_HZ);
  delay(50);

  uint8_t who = 0;
  if (!mpuReadBytes(MPU_REG_WHO_AM_I, &who, 1)) {
    Serial.println("[MPU6050] I2C 无应答，请检查 SDA=GPIO13 / SCL=GPIO4 接线");
    return false;
  }
  Serial.printf("[MPU6050] WHO_AM_I = 0x%02X\n", who);

  // 唤醒并选择 X 轴陀螺仪 PLL 时钟源（精度更高）
  if (!mpuWriteReg(MPU_REG_PWR_MGMT_1, 0x01)) return false;
  delay(20);
  // 硬件低通滤波 DLPF = 3 (42Hz)，有效滤除航模螺旋桨高频振动
  if (!mpuWriteReg(MPU_REG_CONFIG, 0x03)) return false;
  // 内部采样率 = 1kHz / (1 + 9) = 100Hz
  if (!mpuWriteReg(MPU_REG_SMPLRT_DIV, 0x09)) return false;
  // 陀螺仪 ±1000 deg/s (FS_SEL = 2 -> 0x10)
  if (!mpuWriteReg(MPU_REG_GYRO_CONFIG, 0x10)) return false;
  // 加速度计 ±8g (AFS_SEL = 2 -> 0x10)，满足 4G 转弯与重着陆测量不饱和
  if (!mpuWriteReg(MPU_REG_ACCEL_CONFIG, 0x10)) return false;

  // 上电静止陀螺仪零偏校准（约 0.8 秒）
  Serial.println("[MPU6050] 正在校准陀螺仪零偏，请保持机体静止...");
  const int calSamples = 80;
  float sumGx = 0.0f, sumGy = 0.0f, sumGz = 0.0f;
  int validCount = 0;
  for (int i = 0; i < calSamples; ++i) {
    float ax, ay, az, gx, gy, gz;
    if (mpuReadRaw(ax, ay, az, gx, gy, gz)) {
      sumGx += gx;
      sumGy += gy;
      sumGz += gz;
      validCount++;
    }
    delay(10);
  }
  if (validCount > 0) {
    g_gyroBiasX = sumGx / validCount;
    g_gyroBiasY = sumGy / validCount;
    g_gyroBiasZ = sumGz / validCount;
  }
  Serial.printf("[MPU6050] 零偏校准完成: bias=(%.2f, %.2f, %.2f) deg/s\n",
                g_gyroBiasX, g_gyroBiasY, g_gyroBiasZ);
  return true;
}

// ==================== Core 0：高频姿态采集与互补滤波任务 ====================
static void imuTaskCore0(void* pvParameters) {
  (void)pvParameters;
  const TickType_t periodTicks = pdMS_TO_TICKS(1000 / IMU_SAMPLE_RATE_HZ);
  TickType_t lastWakeTime = xTaskGetTickCount();

  float roll = 0.0f;
  float pitch = 0.0f;
  float yaw = 0.0f;
  bool  angleInitialized = false;
  uint32_t lastMicros = micros();

  while (true) {
    vTaskDelayUntil(&lastWakeTime, periodTicks);

    float ax, ay, az, gx, gy, gz;
    if (!mpuReadRaw(ax, ay, az, gx, gy, gz)) {
      continue;
    }

    uint32_t nowMicros = micros();
    float dt = (nowMicros - lastMicros) * 1e-6f;
    lastMicros = nowMicros;
    if (dt <= 0.0f || dt > 0.2f) {
      dt = 1.0f / (float)IMU_SAMPLE_RATE_HZ;
    }

    gx -= g_gyroBiasX;
    gy -= g_gyroBiasY;
    gz -= g_gyroBiasZ;

    float accelRoll  = atan2f(ay, az) * RAD2DEG;
    float accelPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG;

    if (!angleInitialized) {
      roll = accelRoll;
      pitch = accelPitch;
      yaw = 0.0f;
      angleInitialized = true;
    } else {
      roll  = COMP_FILTER_ALPHA * (roll + gx * dt)  + (1.0f - COMP_FILTER_ALPHA) * accelRoll;
      pitch = COMP_FILTER_ALPHA * (pitch + gy * dt) + (1.0f - COMP_FILTER_ALPHA) * accelPitch;
      yaw  += gz * dt;
      if (yaw > 180.0f)  yaw -= 360.0f;
      if (yaw < -180.0f) yaw += 360.0f;
    }

    ImuSample sample;
    sample.timestamp_ms = millis();
    sample.ax = ax;
    sample.ay = ay;
    sample.az = az;
    sample.gx = gx;
    sample.gy = gy;
    sample.gz = gz;
    sample.roll = roll;
    sample.pitch = pitch;
    sample.yaw = yaw;

    if (xQueueSend(g_imuQueue, &sample, 0) != pdTRUE) {
      g_imuDropped++;
    }
  }
}

// ==================== SD 卡 1-bit 初始化与递增目录创建 ====================
static bool initSdAndFlightSession() {
  // 强制 1-bit 模式，释放 GPIO 13 和 GPIO 4 给 MPU6050
  if (!SD_MMC.begin("/sdcard", true)) {
    Serial.println("[SD] 1-bit 挂载失败，请检查 TF 卡是否插入且为 FAT32 格式");
    return false;
  }

  uint8_t cardType = SD_MMC.cardType();
  if (cardType == CARD_NONE) {
    Serial.println("[SD] 未检测到 TF 卡");
    return false;
  }

  uint64_t cardSizeMB = SD_MMC.cardSize() / (1024ULL * 1024ULL);
  Serial.printf("[SD] 1-bit 挂载成功，容量: %llu MB\n", cardSizeMB);

  // 递增创建 /flight_001 ~ /flight_999
  bool created = false;
  for (int idx = 1; idx <= 999; ++idx) {
    snprintf(g_flightDir, sizeof(g_flightDir), "/flight_%03d", idx);
    if (!SD_MMC.exists(g_flightDir)) {
      if (SD_MMC.mkdir(g_flightDir)) {
        created = true;
        break;
      }
    }
  }
  if (!created) {
    Serial.println("[SD] 创建飞行目录失败（目录已满或写保护）");
    return false;
  }

  char csvPath[64];
  snprintf(csvPath, sizeof(csvPath), "%s/telemetry.csv", g_flightDir);
  g_csvFile = SD_MMC.open(csvPath, FILE_WRITE);
  if (!g_csvFile) {
    Serial.printf("[SD] 无法创建 %s\n", csvPath);
    return false;
  }

  g_csvFile.println("timestamp_ms,ax,ay,az,gx,gy,gz,roll,pitch,yaw,img_file");
  g_csvFile.flush();
  Serial.printf("[SD] 本次飞行目录已就绪: %s\n", g_flightDir);
  return true;
}

// ==================== OV2640 摄像头初始化 ====================
static bool initCamera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size   = CAMERA_FRAME_SIZE;
    config.jpeg_quality = CAMERA_JPEG_QUALITY;
    config.fb_count     = 2;
    config.fb_location  = CAMERA_FB_IN_PSRAM;
    config.grab_mode    = CAMERA_GRAB_LATEST;
    Serial.println("[CAM] 检测到 PSRAM，启用双缓冲 CAMERA_GRAB_LATEST");
  } else {
    config.frame_size   = FRAMESIZE_CIF;
    config.jpeg_quality = 16;
    config.fb_count     = 1;
    config.fb_location  = CAMERA_FB_IN_DRAM;
    config.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;
    Serial.println("[CAM] 警告：未检测到 PSRAM，降级为 CIF 单缓冲");
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("[CAM] 初始化失败，错误码: 0x%x\n", err);
    return false;
  }

  // 针对广角航拍的曝光与白平衡微调
  sensor_t* s = esp_camera_sensor_get();
  if (s != nullptr) {
    s->set_exposure_ctrl(s, 1);
    s->set_aec2(s, 1);
    s->set_gain_ctrl(s, 1);
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
  }

  // 丢弃前 3 帧让自动曝光稳定
  for (int i = 0; i < 3; ++i) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb) esp_camera_fb_return(fb);
    delay(40);
  }
  Serial.println("[CAM] OV2640 就绪");
  return true;
}

// ==================== CSV 单行写入（零堆分配） ====================
static void writeCsvRow(const ImuSample& s, const char* imgFileName) {
  char line[160];
  int n = snprintf(
      line, sizeof(line),
      "%lu,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%s\n",
      (unsigned long)s.timestamp_ms,
      s.ax, s.ay, s.az,
      s.gx, s.gy, s.gz,
      s.roll, s.pitch, s.yaw,
      imgFileName ? imgFileName : "");
  if (n > 0) {
    g_csvFile.write((const uint8_t*)line, (size_t)n);
    g_imuRowsSaved++;
  }
}

// ==================== Arduino Setup ====================
void setup() {
  // 关闭 Wi-Fi 与蓝牙：省电 + 杜绝 2.4GHz 干扰航模遥控接收机
  WiFi.mode(WIFI_OFF);
  btStop();

  pinMode(STATUS_LED_PIN, OUTPUT);
  setStatusLed(true); // 初始化期间常亮

  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== ESP32-CAM 航模黑匣子启动 ===");

  // 1. 先挂载 1-bit SD 卡，再初始化 I2C (13/4)，防止 SD 外设覆盖 GPIO4 配置
  if (!initSdAndFlightSession()) {
    haltWithFastBlink("SD 卡初始化失败");
  }

  // 2. 初始化 MPU6050 (SDA=13, SCL=4)
  if (!initMpu6050()) {
    haltWithFastBlink("MPU6050 初始化失败");
  }

  // 3. 初始化 OV2640 摄像头
  if (!initCamera()) {
    haltWithFastBlink("OV2640 摄像头初始化失败");
  }

  // 4. 创建跨核队列并在 Core 0 启动高频姿态采集任务
  g_imuQueue = xQueueCreate(IMU_QUEUE_LENGTH, sizeof(ImuSample));
  if (g_imuQueue == nullptr) {
    haltWithFastBlink("FreeRTOS 队列创建失败");
  }

  BaseType_t ok = xTaskCreatePinnedToCore(
      imuTaskCore0,
      "IMU_Core0",
      4096,
      nullptr,
      2,
      &g_imuTaskHandle,
      0 // 固定运行在 Core 0
  );
  if (ok != pdPASS) {
    haltWithFastBlink("Core 0 姿态任务启动失败");
  }

  g_lastFrameMs = millis();
  g_lastFlushMs = millis();
  g_lastLedMs   = millis();
  g_systemReady = true;
  setStatusLed(false);
  Serial.println("=== 黑匣子开始记录（Core 0: 50Hz IMU, Core 1: JPEG+CSV）===");
}

// ==================== Core 1 主循环：序列帧抓拍 + 队列落盘 + 定时刷盘 ====================
void loop() {
  if (!g_systemReady) {
    delay(100);
    return;
  }

  const uint32_t frameIntervalMs = 1000 / TARGET_VIDEO_FPS;
  uint32_t nowMs = millis();
  char capturedImgName[24] = {0};

  // 1. 按目标帧率抓拍并独立保存单帧 JPEG（写完立即 close 防断电损坏）
  if (nowMs - g_lastFrameMs >= frameIntervalMs) {
    g_lastFrameMs = nowMs;
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb != nullptr) {
      uint32_t frameTs = millis();
      snprintf(capturedImgName, sizeof(capturedImgName), "%08lu.jpg", (unsigned long)frameTs);

      char fullImgPath[64];
      snprintf(fullImgPath, sizeof(fullImgPath), "%s/%s", g_flightDir, capturedImgName);

      File imgFile = SD_MMC.open(fullImgPath, FILE_WRITE);
      if (imgFile) {
        size_t written = imgFile.write(fb->buf, fb->len);
        imgFile.close();
        if (written == fb->len) {
          g_framesSaved++;
        } else {
          capturedImgName[0] = '\0';
        }
      } else {
        capturedImgName[0] = '\0';
      }
      esp_camera_fb_return(fb);
    }
  }

  // 2. 排空 Core 0 缓冲的姿态数据并写入 CSV；若本轮有新照片，挂载在最新一行
  UBaseType_t pending = uxQueueMessagesWaiting(g_imuQueue);
  ImuSample sample;
  bool attachedImg = false;
  for (UBaseType_t i = 0; i < pending; ++i) {
    if (xQueueReceive(g_imuQueue, &sample, 0) == pdTRUE) {
      g_lastSample = sample;
      g_hasLastSample = true;
      bool isLastInBatch = (i + 1 == pending);
      if (isLastInBatch && capturedImgName[0] != '\0') {
        writeCsvRow(sample, capturedImgName);
        attachedImg = true;
      } else {
        writeCsvRow(sample, "");
      }
    }
  }
  if (!attachedImg && capturedImgName[0] != '\0' && g_hasLastSample) {
    ImuSample fallback = g_lastSample;
    fallback.timestamp_ms = millis();
    writeCsvRow(fallback, capturedImgName);
  }

  // 3. 防炸机断电保护：每 1.5 秒强制 flush CSV 到 TF 卡
  nowMs = millis();
  if (nowMs - g_lastFlushMs >= CSV_FLUSH_INTERVAL_MS) {
    g_csvFile.flush();
    g_lastFlushMs = nowMs;
    Serial.printf("[REC] dir=%s frames=%lu imu_rows=%lu dropped=%lu\n",
                  g_flightDir,
                  (unsigned long)g_framesSaved,
                  (unsigned long)g_imuRowsSaved,
                  (unsigned long)g_imuDropped);
  }

  // 4. 背面红灯每 500ms 闪烁一次作为正常录像心跳
  if (nowMs - g_lastLedMs >= 500) {
    g_lastLedMs = nowMs;
    g_ledState = !g_ledState;
    setStatusLed(g_ledState);
  }

  // 适当让出 CPU 时间片，避免看门狗报警
  delay(2);
}
