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

void setup() {
  Serial.end();

  Serial2.begin(115200);
  Serial2.println("SimpleFOC FOC闭环控制测试");

  // 初始化传感器
  sensor.init();
  motor.linkSensor(&sensor);
  
  // 驱动器配置
  driver.voltage_power_supply = 12;
  driver.voltage_limit = 6;
  driver.init();
  motor.linkDriver(&driver);
  
  // 电机参数配置
  motor.voltage_limit = 6;
  motor.controller = MotionControlType::velocity;
  
  // 速度PID控制器参数 - 保守值
  motor.PID_velocity.P = 0.2;
  motor.PID_velocity.I = 2.0;
  motor.PID_velocity.D = 0;
  motor.PID_velocity.output_ramp = 1000;
  motor.PID_velocity.limit = 6;
  
  // 低通滤波器
  motor.LPF_velocity.Tf = 0.01;
  
  // 初始化电机
  motor.init();
  
  // FOC初始化
  Serial2.println("开始FOC校准...");
  motor.initFOC();
  Serial2.println("FOC校准完成");
  
  Serial2.println("初始化完成");
  Serial2.println("发送命令:");
  Serial2.println("T<速度> - 设置目标速度 (rad/s)");
  Serial2.println("例如: T10 设置速度为10 rad/s");
  
  _delay(1000);
}

void loop() {
  // FOC算法执行
  motor.loopFOC();
  
  // 速度闭环控制
  motor.move(target_velocity);
  
  // 串口命令处理
  handleSerialCommands();
  
  // 状态监控
  static unsigned long last_print = 0;
  if (millis() - last_print > 200) {
    Serial2.print("目标: ");
    Serial2.print(target_velocity);
    Serial2.print(" rad/s, 实际: ");
    Serial2.print(motor.shaft_velocity);
    Serial2.print(" rad/s, 角度: ");
    Serial2.println(motor.shaft_angle);
    last_print = millis();
  }
  
  delay(10);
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
              Serial2.print("设置目标速度为: ");
              Serial2.print(target_velocity);
              Serial2.println(" rad/s");
            }
            break;
            
          default:
            Serial2.println("可用命令:");
            Serial2.println("T<速度> - 设置速度");
            break;
        }
      }
      
      received_chars = "";
    }
  }
}