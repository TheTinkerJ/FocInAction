#include <Wire.h>

// AS5600传感器地址和寄存器定义
#define AS5600_ADDR 0x36
#define ANGLE_H 0x0E
#define ANGLE_L 0x0F

void setup() {

  Serial.end();
  Serial2.begin(115200);
  Wire.begin();
  
  // 检查AS5600连接
  Wire.beginTransmission(AS5600_ADDR);
  if (Wire.endTransmission() == 0) {
    Serial2.println("AS5600 传感器连接成功");
  } else {
    Serial2.println("AS5600 传感器连接失败");
  }
}

uint16_t readRawAngle() {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(ANGLE_H);
  Wire.endTransmission(false);
  Wire.requestFrom(AS5600_ADDR, 2);
  
  if (Wire.available() >= 2) {
    uint16_t h = Wire.read();
    uint16_t l = Wire.read();
    return ((h << 8) | l) & 0x0FFF; // 12bit 屏蔽
  }
  return 0;
}

void loop() {
  uint16_t raw = readRawAngle();
  float angle = raw * 2.0f * PI / 4096.0f;
  
  Serial2.print("Raw: ");
  Serial2.print(raw);
  Serial2.print("\tAngle: ");
  Serial2.println(angle, 6);
  
  delay(50);
}