#include <Arduino.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include "commands.h"

// I2Cdevlib by Jeff Rowberg:
// Arduino IDE -> Library Manager / ZIP library: I2Cdev + MPU6050
#include "I2Cdev.h"
#include "MPU6050.h"

// ========== НАСТРОЙКИ ==========
// Используем диапазон +-250 deg/s, потому что у него самая высокая точность.
// Для MPU6050 чувствительность при этом равна 131 LSB / (deg/s).
static const float GYRO_LSB_PER_DPS = 131.0f;
static const float DEG_TO_RAD_F = 0.017453292519943295f;

// ========== ГЛОБАЛЬНЫЙ ОБЪЕКТ ==========
MPU6050 mpu;

static bool mpuInitialized = false;
static bool mpuConnected = false;
static bool gyroCalibrated = false;

static unsigned long lastMpuTime = 0;
static float pitch = 0.0f;
static float roll = 0.0f;
static float yaw = 0.0f;

// ========== ИНИЦИАЛИЗАЦИЯ ==========
// Здесь только запускаем I2C и проверяем датчик.
// Калибровку специально НЕ делаем здесь каждый раз при измерении.
void initMpu6050() {
  Wire.begin();
  Wire.setClock(400000); // 400kHz I2C clock
  
  delay(50); // Даем датчику время на запуск после включения шины
  
  mpu.initialize();
  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
  mpu.setDLPFMode(MPU6050_DLPF_BW_20);

  // Китайские клоны MPU6050 часто имеют Device ID отличный от 0x34 
  // (например 0x38 от MPU6500 или 0, 0x39). mpu.testConnection() жестко проверяет 0x34.
  // Поэтому проверяем, что оттуда читается хоть что-то адекватное:
  uint8_t devId = mpu.getDeviceID();
  if (devId != 0 && devId != 0xFF) {
    mpuConnected = true;
  } else {
    mpuConnected = mpu.testConnection();
  }
  
  mpuInitialized = true;
  gyroCalibrated = false;
}

static bool ensureMpuReady() {
  if (!mpuInitialized) {
    initMpu6050();
  }
  if (!mpuConnected) {
    // Попробуем инициализировать еще раз или разбудить
    Wire.begin();
    delay(10);
    mpu.initialize();
    
    uint8_t devId = mpu.getDeviceID();
    if (devId != 0 && devId != 0xFF) {
      mpuConnected = true;
    } else {
      mpuConnected = mpu.testConnection();
    }
  }
  return mpuConnected;
}

static bool calibrateGyroOnce() {
  if (gyroCalibrated) {
    return false;
  }

  // ВАЖНО: во время этой калибровки машинка должна стоять неподвижно.
  // CalibrateGyro() из I2Cdevlib считает смещение гироскопа и записывает offset'ы.
  delay(300);
  mpu.setXGyroOffset(0);
  mpu.setYGyroOffset(0);
  mpu.setZGyroOffset(0);
  
  // Библиотечная функция калибровки печатает "......" в Serial порт,
  // что ломает JSON пакет. Обернем эти принты символами перевода каретки.
  Serial.println();
  Serial.println(F("{\"type\":\"system\",\"message\":\"MPU6050 calibration started...\"}"));
  mpu.CalibrateGyro(6);
  Serial.println();
  Serial.println(F("{\"type\":\"system\",\"message\":\"MPU6050 calibration done.\"}"));
  
  gyroCalibrated = true;
  return true;
}

static float rawGyroToRadSec(int16_t rawValue) {
  float degPerSec = ((float)rawValue) / GYRO_LSB_PER_DPS;
  return degPerSec * DEG_TO_RAD_F;
}

// ========== УГЛОВАЯ СКОРОСТЬ ==========
// Возвращаем уже физическую величину: rad/s, а не сырые LSB.
CmdResult handleMpu6050(JsonObject params) {
  if (!ensureMpuReady()) {
    return CmdResult(1, "", "MPU6050 not connected");
  }

  calibrateGyroOnce();

  int16_t rawAx, rawAy, rawAz;
  int16_t rawGx, rawGy, rawGz;
  mpu.getMotion6(&rawAx, &rawAy, &rawAz, &rawGx, &rawGy, &rawGz);

  float gyroX = rawGyroToRadSec(rawGx);
  float gyroY = rawGyroToRadSec(rawGy);
  float gyroZ = rawGyroToRadSec(rawGz);

  unsigned long now = millis();
  if (lastMpuTime == 0) lastMpuTime = now;
  float dt = (now - lastMpuTime) / 1000.0f;
  lastMpuTime = now;

  float accPitch = atan2((float)rawAy, sqrt((float)rawAx * rawAx + (float)rawAz * rawAz)) * 180.0f / PI;
  float accRoll = atan2(-(float)rawAx, (float)rawAz) * 180.0f / PI;

  float gX_dps = gyroX * (180.0f / PI);
  float gY_dps = gyroY * (180.0f / PI);
  float gZ_dps = gyroZ * (180.0f / PI);

  pitch = 0.98f * (pitch + gX_dps * dt) + 0.02f * accPitch;
  roll  = 0.98f * (roll  + gY_dps * dt) + 0.02f * accRoll;
  yaw   += gZ_dps * dt;

  float gxOut = round(gyroX * 10000.0f) / 10000.0f;
  float gyOut = round(gyroY * 10000.0f) / 10000.0f;
  float gzOut = round(gyroZ * 10000.0f) / 10000.0f;

  float pitchOut = round(pitch * 10000.0f) / 10000.0f;
  float rollOut = round(roll * 10000.0f) / 10000.0f;
  float yawOut = round(yaw * 10000.0f) / 10000.0f;

  char gX[12], gY[12], gZ[12];
  char pOut[12], rOut[12], ywOut[12];
  dtostrf(gxOut, 1, 4, gX);
  dtostrf(gyOut, 1, 4, gY);
  dtostrf(gzOut, 1, 4, gZ);
  dtostrf(pitchOut, 1, 4, pOut);
  dtostrf(rollOut, 1, 4, rOut);
  dtostrf(yawOut, 1, 4, ywOut);

  char out_buf[128];
  /*snprintf(out_buf, sizeof(out_buf),
      "{\"gyro_x\":%s,\"gyro_y\":%s,\"gyro_z\":%s,\"pitch\":%s,\"roll\":%s,\"yaw\":%s}",
      gX, gY, gZ, pOut, rOut, ywOut
  );*/
    snprintf(out_buf, sizeof(out_buf),
      "{\"gyro_x\":%s,\"gyro_y\":%s,\"gyro_z\":%s}",
      gX, gY, gZ
  );

  return CmdResult(0, String(out_buf), "");
}
