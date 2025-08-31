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

// 目标速度 (rad/s)
float target_velocity = 0;

// 启动助推标志
bool startup_boost_needed = true;

void setup() {
  Serial.end();
  delay(1000);
  
  Serial2.begin(115200);
  Serial2.println("=== 改进版 FOC 测试程序 ===");
  
  // 初始化传感器
  sensor.init();
  motor.linkSensor(&sensor);
  
  // 驱动器配置 - 增加电压限制
  driver.voltage_power_supply = 12;
  driver.voltage_limit = 8;  // 提高到8V
  driver.init();
  motor.linkDriver(&driver);
  
  // 电机参数配置
  motor.voltage_limit = 8;  // 提高电压限制
  motor.controller = MotionControlType::velocity;
  
  // 改进的PID参数 - 更适合小电机启动
  motor.PID_velocity.P = 0.3;   // 稍微增加P值
  motor.PID_velocity.I = 0.5;   // 大幅降低I值，避免积分饱和
  motor.PID_velocity.D = 0.01;  // 增加一点D值，提高稳定性
  motor.PID_velocity.output_ramp = 10000;  // 放宽输出斜坡限制
  motor.PID_velocity.limit = 8;  // 提高PID输出限制
  
  // 低通滤波器
  motor.LPF_velocity.Tf = 0.05;  // 增加滤波时间常数，提高稳定性
  
  // 电流限制（如果适用）
  motor.current_limit = 1.0;  // 设置电流限制
  
  // 初始化电机
  if (!motor.init()) {
    Serial2.println("电机初始化失败!");
    while(1) delay(1000);
  }
  
  // FOC初始化 - 增加对准电压
  Serial2.println("开始FOC校准...");
  motor.voltage_sensor_align = 4.0;  // 增加对准电压
  motor.initFOC();
  Serial2.println("FOC校准完成");
  
  Serial2.println("初始化完成");
  Serial2.println("发送命令:");
  Serial2.println("T<速度> - 设置目标速度 (rad/s)");
  Serial2.println("B - 执行启动助推");
  Serial2.println("例如: T5 设置速度为5 rad/s");
}

void loop() {
  // FOC算法执行
  motor.loopFOC();
  
  // 速度闭环控制
  if (target_velocity != 0 && startup_boost_needed) {
    // 如果目标速度不为0且需要启动助推，则执行启动助推
    executeStartupBoost();
    startup_boost_needed = false;
  } else {
    motor.move(target_velocity);
  }
  
  // 串口命令处理
  handleSerialCommands();
  
  // 状态监控
  static unsigned long last_print = 0;
  if (millis() - last_print > 300) {
    Serial2.print("目标: ");
    Serial2.print(target_velocity);
    Serial2.print(", 实际: ");
    Serial2.print(motor.shaft_velocity);
    Serial2.print(", 电压: ");
    Serial2.print(motor.voltage.q);
    Serial2.print(", 角度: ");
    Serial2.println(motor.shaft_angle);
    last_print = millis();
  }
  
  delay(10);
}

// 启动助推函数
void executeStartupBoost() {
  Serial2.println("执行启动助推...");
  
  // 保存当前控制器模式
  MotionControlType original_controller = motor.controller;
  
  // 切换到扭矩控制模式
  motor.controller = MotionControlType::torque;
  
  // 给一个短时间的启动扭矩
  unsigned long start_time = millis();
  while (millis() - start_time < 300) {  // 300ms启动助推
    motor.move(1.5);  // 1.5V启动电压
    motor.loopFOC();
    delay(5);
  }
  
  // 恢复原来的控制模式
  motor.controller = original_controller;
  
  Serial2.println("启动助推完成");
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
          case 'T':
          case 't':
            // 设置目标速度
            {
              float new_target = received_chars.substring(1).toFloat();
              target_velocity = new_target;
              startup_boost_needed = true;  // 重新设置启动助推标志
              Serial2.print("设置目标速度为: ");
              Serial2.print(target_velocity);
              Serial2.println(" rad/s");
            }
            break;
            
          case 'B':
          case 'b':
            // 执行启动助推
            executeStartupBoost();
            break;
            
          default:
            Serial2.println("可用命令:");
            Serial2.println("T<速度> - 设置速度");
            Serial2.println("B - 执行启动助推");
            break;
        }
      }
      
      received_chars = "";
    }
  }
}