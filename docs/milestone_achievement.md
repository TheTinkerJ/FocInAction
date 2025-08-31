# 20250831_FOC速度控制初步实现里程碑

## 日期
2025年8月31日

## 里程碑
成功实现初步速度控制

## 描述
经过长时间的调试和参数优化，FOC控制系统终于实现了初步的速度控制功能。这是整个项目的一个重要里程碑，标志着我们已经克服了最基本的硬件和软件配置问题。

## 关键突破点
1. 解决了传感器方向问题
2. 优化了PID参数配置
3. 调整了电压限制和控制循环频率
4. 正确配置了驱动器使能信号
5. 实现了稳定的闭环速度控制

## 实现代码
```cpp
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

// 目标电压 (在torque模式下)或目标速度(在velocity模式下)
float target_value = 0;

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
  driver.voltage_limit = 3.0;  // 降低到3V确保安全
  driver.init();
  driver.enable();  // 显式使能驱动器
  motor.linkDriver(&driver);
  
  // 电机参数配置
  motor.voltage_limit = 3.0;  // 降低到3V确保安全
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
  
  // 扭矩控制（电压控制）或速度控制
  motor.move(target_value);
  
  // 串口命令处理
  handleSerialCommands();
  
  // 状态监控 - 使用millis节流，不阻塞循环
  static unsigned long last_print = 0;
  if (millis() - last_print > 200) {
    Serial2.print("模式: ");
    Serial2.print((int)motor.controller);
    Serial2.print(", 目标: ");
    Serial2.print(target_value);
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
                target_value = new_target;
                Serial2.print("设置目标电压为: ");
                Serial2.print(target_value);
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
            // 设置极简PID参数
            motor.PID_velocity.P = 0.05;
            motor.PID_velocity.I = 0;
            motor.PID_velocity.D = 0;
            motor.PID_velocity.limit = 2.7;
            motor.LPF_velocity.Tf = 0.02;
            target_value = 0;  // 重置目标值
            Serial2.println("已切换到速度模式，发送T<速度>设置目标速度");
            break;
            
          case 'T':
          case 't':
            // 设置目标速度（仅在速度模式下有效）
            if (motor.controller == MotionControlType::velocity) {
              float new_target = received_chars.substring(1).toFloat();
              if (new_target >= 0 && new_target <= 10) {  // 限制速度范围
                target_value = new_target;
                Serial2.print("设置目标速度为: ");
                Serial2.print(target_value);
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
```

## 意义
这一进展为后续的性能优化和功能扩展奠定了坚实的基础。我们现在可以：
- 在不同速度下测试电机性能
- 进一步优化PID参数
- 实现更复杂的速度控制策略
- 开始考虑位置控制和其他高级功能

## 后续步骤
1. 继续优化PID参数以获得更好的速度响应
2. 测试更宽的速度范围
3. 实现加速度控制
4. 添加位置控制功能
5. 进行负载测试以评估系统性能

## 备注
这个里程碑的达成离不开系统性的调试方法和坚持不懈的努力。记录这个进展以激励团队继续前进。