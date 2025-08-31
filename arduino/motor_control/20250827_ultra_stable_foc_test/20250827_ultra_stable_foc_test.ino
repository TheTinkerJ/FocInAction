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

// 目标电压 (在torque模式下)
float target_voltage = 0;

void setup() {
  Serial.end();
  delay(1000);
  
  Serial2.begin(115200);
  Serial2.println("=== 阶段1: FOC扭矩控制测试 ===");
  
  // 初始化传感器
  sensor.init();
  motor.linkSensor(&sensor);
  
  // 驱动器配置 - 降低电压限制确保安全
  driver.voltage_power_supply = 12;
  driver.voltage_limit = 6.0;  // 降低到3V确保安全
  driver.init();
  driver.enable();  // 显式使能驱动器
  motor.linkDriver(&driver);
  
  // 电机参数配置
  motor.voltage_limit = 6.0;  // 降低到3V确保安全
  motor.torque_controller = TorqueControlType::voltage;  // 明确指定扭矩控制器类型
  
  // 电机控制模式 - 扭矩控制模式进行测试
  motor.controller = MotionControlType::torque;
  
  // FOC初始化 - 降低对准电压
  Serial2.println("开始FOC校准...");
  motor.voltage_sensor_align = 2.0;  // 降低对准电压
  motor.init();
  motor.initFOC();
  Serial2.println("FOC校准完成");
  
  // 打印传感器方向
  Serial2.print("传感器方向: ");
  Serial2.println(motor.sensor_direction == Direction::CW ? "CW" : "CCW");
  
  Serial2.println("初始化完成");
  Serial2.println("发送命令:");
  Serial2.println("m<电压> - 设置目标电压 (例如: m0.5)");
  Serial2.println("d - 切换传感器方向并重新FOC校准");
  Serial2.println("v - 切换到速度模式");
}

void loop() {
  // FOC算法执行
  motor.loopFOC();
  
  // 扭矩控制（电压控制）
  motor.move(target_voltage);
  
  // 串口命令处理
  handleSerialCommands();
  
  // 状态监控 - 使用millis节流，不阻塞循环
  static unsigned long last_print = 0;
  if (millis() - last_print > 200) {
    Serial2.print("模式: ");
    Serial2.print((int)motor.controller);
    Serial2.print(", 目标: ");
    Serial2.print(target_voltage);
    Serial2.print(", 角度: ");
    Serial2.print(motor.shaft_angle, 4);
    Serial2.print(", 速度: ");
    Serial2.print(motor.shaft_velocity, 3);
    Serial2.print(", 电压: ");
    Serial2.println(motor.voltage.q, 3);
    last_print = millis();
  }
  
  // 移除delay，让控制循环尽可能快
}

// 串口命令处理函数
void handleSerialCommands() {
  static String received_chars;
  
  while (Serial2.available()) {
    char inChar = (char)Serial2.read();
    received_chars += inChar;
    
    if (inChar == '\n') {
      received_chars.trim();
      
      if (received_chars.length() > 0) {
        char command = received_chars.charAt(0);
        
        switch (command) {
          case 'm':
            // 设置目标电压
            {
              float new_target = received_chars.substring(1).toFloat();
              if (new_target >= -3.0 && new_target <= 3.0) {  // 限制电压范围
                target_voltage = new_target;
                Serial2.print("设置目标电压为: ");
                Serial2.print(target_voltage);
                Serial2.println(" V");
              } else {
                Serial2.println("电压应在-3.0到3.0V之间");
              }
            }
            break;
            
          case 'd':
            // 切换传感器方向并重新FOC校准
            motor.disable();
            // 先切换方向
            motor.sensor_direction = (motor.sensor_direction == Direction::CW) ? Direction::CCW : Direction::CW;
            // 重新进行FOC校准
            motor.initFOC();
            Serial2.println("重新FOC校准完成，方向已切换");
            motor.enable();
            break;
            
          case 'v':
            // 切换到速度模式
            motor.controller = MotionControlType::velocity;
            // 设置优化后的PID参数
            motor.PID_velocity.P = 0.15;
            motor.PID_velocity.I = 0.2;
            motor.PID_velocity.D = 0;
            motor.PID_velocity.limit = 5.5;
            motor.LPF_velocity.Tf = 0.02;
            Serial2.println("已切换到速度模式，发送T<速度>设置目标速度");
            break;
            
          case 'T':
          case 't':
            // 设置目标速度（仅在速度模式下有效）
            if (motor.controller == MotionControlType::velocity) {
              float new_target = received_chars.substring(1).toFloat();
              if (new_target >= 0 && new_target <= 200) {  // 限制速度范围
                target_voltage = new_target;
                Serial2.print("设置目标速度为: ");
                Serial2.print(target_voltage);
                Serial2.println(" rad/s");
              } else {
                Serial2.println("速度应在0-10 rad/s之间");
              }
            } else {
              Serial2.println("请先切换到速度模式(v)");
            }
            break;
            
          default:
            Serial2.println("可用命令:");
            Serial2.println("m<电压> - 设置电压 (-3.0到3.0V)");
            Serial2.println("d - 切换传感器方向");
            Serial2.println("v - 切换到速度模式");
            Serial2.println("T<速度> - 设置速度 (0-10 rad/s，仅速度模式)");
            break;
        }
      }
      
      received_chars = "";
    }
  }
}