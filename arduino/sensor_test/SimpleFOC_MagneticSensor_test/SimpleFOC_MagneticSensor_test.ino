#include <SimpleFOC.h>

// 硬件引脚定义
#define PWM_A    PA8
#define PWM_B    PA9  
#define PWM_C    PA10
#define ENABLE   PA12

// 使用SimpleFOC官方的AS5600传感器类
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);

// 电机和驱动器
BLDCMotor motor = BLDCMotor(7);  // 7极对数
BLDCDriver3PWM driver = BLDCDriver3PWM(PWM_A, PWM_B, PWM_C, ENABLE);

void setup() {
  Serial.end();
  Serial2.begin(115200);
  Serial2.println("SimpleFOC MagneticSensorI2C 测试");

  // 初始化传感器
  sensor.init();
  motor.linkSensor(&sensor);
  
  // 驱动器配置
  driver.voltage_power_supply = 12;
  driver.voltage_limit = 6;
  driver.init();
  motor.linkDriver(&driver);
  
  // 电机初始化
  motor.controller = MotionControlType::velocity_openloop;
  motor.voltage_limit = 6;
  motor.init();

  Serial2.println("初始化完成");
  Serial2.println("电机将开始缓慢转动...");
  
  _delay(1000);
}

void loop() {
  // 开环速度控制，非常低的速度
  motor.move(5); // 5 rad/s，很慢的速度
  
  // 打印状态信息
  static unsigned long last_print = 0;
  if (millis() - last_print > 100) {
    Serial2.print("Angle: ");
    Serial2.print(motor.shaft_angle);
    Serial2.print("\tVelocity: ");
    Serial2.println(motor.shaft_velocity);
    last_print = millis();
  }
  
  delay(10);
}