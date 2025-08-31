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

void setup() {
  Serial.end();
  delay(1000);
  
  Serial2.begin(115200);
  Serial2.println("=== 稳定版 FOC 控制程序 (带电流检测) ===");
  
  // 初始化传感器
  sensor.init();
  motor.linkSensor(&sensor);
  
  // 驱动器配置 - 保守电压限制
  driver.voltage_power_supply = 12;
  driver.voltage_limit = 6;  // 降低电压限制提高稳定性
  driver.init();
  motor.linkDriver(&driver);
  
  // 电机参数配置
  motor.voltage_limit = 6;
  motor.controller = MotionControlType::velocity;
  
  // 保守的PID参数 - 提高稳定性
  motor.PID_velocity.P = 0.1;   // 进一步降低P值
  motor.PID_velocity.I = 0.2;   // 进一步降低I值
  motor.PID_velocity.D = 0.005; // 降低D值
  motor.PID_velocity.output_ramp = 5000;  // 限制输出斜坡
  motor.PID_velocity.limit = 6;
  
  // 低通滤波器 - 增加滤波
  motor.LPF_velocity.Tf = 0.1;
  
  // 电流限制
  motor.current_limit = 0.8;
  
  // 禁用相电阻补偿（减少不稳定因素）
  motor.phase_resistance = 0;  // 禁用相电阻补偿
  
  // 初始化电机
  if (!motor.init()) {
    Serial2.println("电机初始化失败!");
    while(1) delay(1000);
  }
  
  // FOC初始化 - 保守对准电压
  Serial2.println("开始FOC校准...");
  motor.voltage_sensor_align = 2.0;  // 降低对准电压
  motor.initFOC();
  Serial2.println("FOC校准完成");
  
  Serial2.println("初始化完成");
  Serial2.println("发送命令:");
  Serial2.println("T<速度> - 设置目标速度 (rad/s)");
  Serial2.println("例如: T3 设置速度为3 rad/s");
}

void loop() {
  // FOC算法执行
  motor.loopFOC();
  
  // 速度闭环控制
  motor.move(target_velocity);
  
  // 电流检测
  readCurrents();
  
  // 串口命令处理
  handleSerialCommands();
  
  // 状态监控
  static unsigned long last_print = 0;
  if (millis() - last_print > 500) {  // 降低打印频率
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
  
  delay(20);  // 增加循环延迟，降低控制频率
}

// 电流检测函数
void readCurrents() {
  // 读取ADC值并转换为电流（需要根据实际电路调整转换系数）
  int adc_a = analogRead(CURRENT_A);
  int adc_b = analogRead(CURRENT_B);
  
  // 简单转换（需要根据实际电路调整）
  current_a = (adc_a * 3.3 / 4095.0 - 1.65) / 0.1;  // 假设100mV/A传感器
  current_b = (adc_b * 3.3 / 4095.0 - 1.65) / 0.1;  // 假设100mV/A传感器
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
              if (new_target >= 0 && new_target <= 50) {  // 限制最大速度
                target_velocity = new_target;
                Serial2.print("设置目标速度为: ");
                Serial2.print(target_velocity);
                Serial2.println(" rad/s");
              } else {
                Serial2.println("速度应在0-50 rad/s之间");
              }
            }
            break;
            
          default:
            Serial2.println("可用命令:");
            Serial2.println("T<速度> - 设置速度 (0-50 rad/s)");
            break;
        }
      }
      
      received_chars = "";
    }
  }
}