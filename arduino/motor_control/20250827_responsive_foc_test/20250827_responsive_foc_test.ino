#include <SimpleFOC.h>

// 硬件引脚定义
#define PWM_A    PA8
#define PWM_B    PA9  
#define PWM_C    PA10
#define ENABLE   PA12

// 电流检测引脚
#define CURRENT_A PA0
#define CURRENT_B PA1

// 使用SimpleFOC官方的AS5600传感器类
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);

// 电机和驱动器
BLDCMotor motor = BLDCMotor(7);  // 7极对数
BLDCDriver3PWM driver = BLDCDriver3PWM(PWM_A, PWM_B, PWM_C, ENABLE);

// 目标速度 (rad/s)
float target_velocity = 0;

// 电流变量
float current_a = 0;
float current_b = 0;

// 启动助推标志
bool startup_boost_needed = true;

void setup() {
  Serial.end();
  delay(1000);
  
  Serial2.begin(115200);
  Serial2.println("=== 响应式 FOC 控制程序 ===");
  
  // 初始化传感器
  sensor.init();
  motor.linkSensor(&sensor);
  
  // 驱动器配置
  driver.voltage_power_supply = 12;
  driver.voltage_limit = 8;  // 适当提高电压限制
  driver.init();
  motor.linkDriver(&driver);
  
  // 电机参数配置
  motor.voltage_limit = 8;
  motor.controller = MotionControlType::velocity;
  
  // 改进的PID参数 - 提高响应性
  motor.PID_velocity.P = 0.2;   // 适中P值
  motor.PID_velocity.I = 0.5;   // 适中I值
  motor.PID_velocity.D = 0.01;  // 适中D值
  motor.PID_velocity.output_ramp = 10000;  // 放宽输出斜坡
  motor.PID_velocity.limit = 8;
  
  // 低通滤波器
  motor.LPF_velocity.Tf = 0.05;
  
  // 电流限制
  motor.current_limit = 1.0;
  
  // 初始化电机
  if (!motor.init()) {
    Serial2.println("电机初始化失败!");
    while(1) delay(1000);
  }
  
  // FOC初始化
  Serial2.println("开始FOC校准...");
  motor.voltage_sensor_align = 3.0;
  motor.initFOC();
  Serial2.println("FOC校准完成");
  
  Serial2.println("初始化完成");
  Serial2.println("发送命令:");
  Serial2.println("T<速度> - 设置目标速度 (rad/s)");
  Serial2.println("B - 执行启动助推");
  Serial2.println("S - 停止电机");
  Serial2.println("例如: T5 设置速度为5 rad/s");
}

void loop() {
  // FOC算法执行
  motor.loopFOC();
  
  // 速度闭环控制
  if (target_velocity != 0 && startup_boost_needed) {
    // 执行启动助推
    executeStartupBoost();
    startup_boost_needed = false;
  } else {
    motor.move(target_velocity);
  }
  
  // 电流检测
  readCurrents();
  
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
    Serial2.print(", Ia: ");
    Serial2.print(current_a);
    Serial2.print(", Ib: ");
    Serial2.println(current_b);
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
  while (millis() - start_time < 500) {  // 500ms启动助推
    motor.move(2.0);  // 2V启动电压
    motor.loopFOC();
    delay(5);
  }
  
  // 恢复原来的控制模式
  motor.controller = original_controller;
  
  Serial2.println("启动助推完成");
}

// 电流检测函数
void readCurrents() {
  // 读取ADC值并转换为电流
  int adc_a = analogRead(CURRENT_A);
  int adc_b = analogRead(CURRENT_B);
  
  // 转换为电流值（需要根据实际传感器调整系数）
  current_a = (adc_a * 3.3 / 4095.0 - 1.65) / 0.1;
  current_b = (adc_b * 3.3 / 4095.0 - 1.65) / 0.1;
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
              if (new_target >= 0 && new_target <= 50) {
                target_velocity = new_target;
                startup_boost_needed = true;  // 需要启动助推
                Serial2.print("设置目标速度为: ");
                Serial2.print(target_velocity);
                Serial2.println(" rad/s");
              } else {
                Serial2.println("速度应在0-50 rad/s之间");
              }
            }
            break;
            
          case 'B':
          case 'b':
            // 执行启动助推
            executeStartupBoost();
            break;
            
          case 'S':
          case 's':
            // 停止电机
            target_velocity = 0;
            startup_boost_needed = false;
            Serial2.println("电机已停止");
            break;
            
          default:
            Serial2.println("可用命令:");
            Serial2.println("T<速度> - 设置速度 (0-50 rad/s)");
            Serial2.println("B - 执行启动助推");
            Serial2.println("S - 停止电机");
            break;
        }
      }
      
      received_chars = "";
    }
  }
}