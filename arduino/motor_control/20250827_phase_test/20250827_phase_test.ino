#include <SimpleFOC.h>

// 硬件引脚定义
#define PWM_A    PA8
#define PWM_B    PA9  
#define PWM_C    PA10
#define ENABLE   PA12

// 电机和驱动器
BLDCMotor motor = BLDCMotor(7);
BLDCDriver3PWM driver = BLDCDriver3PWM(PWM_A, PWM_B, PWM_C, ENABLE);

// 测试模式
int test_mode = 0;  // 0=停止, 1=相A高, 2=相B高, 3=相C高, 4=两相交替

void setup() {
  Serial.end();
  delay(1000);
  
  Serial2.begin(115200);
  Serial2.println("=== 相序测试程序 ===");
  Serial2.println("发送命令:");
  Serial2.println("0 - 停止");
  Serial2.println("1 - 相A高电平");
  Serial2.println("2 - 相B高电平");
  Serial2.println("3 - 相C高电平");
  Serial2.println("4 - 两相交替测试");
  Serial2.println("5 - 三相全开测试");
  Serial2.println("6 - 相序交换测试 (AB交换)");
  
  // 驱动器配置
  driver.voltage_power_supply = 12;
  driver.voltage_limit = 4;  // 限制电压保护电机
  driver.enable_active_high = true;  // 使能高电平有效
  
  if (!driver.init()) {
    Serial2.println("驱动器初始化失败!");
    while(1) delay(1000);
  }
  
  motor.linkDriver(&driver);
  motor.voltage_limit = 4;
  
  if (!motor.init()) {
    Serial2.println("电机初始化失败!");
    while(1) delay(1000);
  }
  
  Serial2.println("初始化完成");
}

void loop() {
  // 处理串口命令
  handleSerialCommands();
  
  // 根据测试模式执行相应操作
  switch (test_mode) {
    case 0:  // 停止
      driver.setPwm(0, 0, 0);
      break;
      
    case 1:  // 相A高电平
      driver.setPwm(3, 0, 0);  // 3V给相A
      break;
      
    case 2:  // 相B高电平
      driver.setPwm(0, 3, 0);  // 3V给相B
      break;
      
    case 3:  // 相C高电平
      driver.setPwm(0, 0, 3);  // 3V给相C
      break;
      
    case 4:  // 两相交替测试
      alternatePhases();
      break;
      
    case 5:  // 三相全开测试
      driver.setPwm(2, 2, 2);  // 三相都给2V
      break;
      
    case 6:  // 相序交换测试
      testPhaseSwap();
      break;
  }
  
  // 状态监控
  static unsigned long last_print = 0;
  if (millis() - last_print > 1000) {
    Serial2.print("测试模式: ");
    Serial2.println(test_mode);
    last_print = millis();
  }
  
  delay(10);
}

// 两相交替测试
void alternatePhases() {
  static unsigned long last_switch = 0;
  static int phase_state = 0;
  
  if (millis() - last_switch > 1000) {  // 每秒切换一次
    phase_state = (phase_state + 1) % 3;
    last_switch = millis();
  }
  
  switch (phase_state) {
    case 0:  // AB相
      driver.setPwm(2, 2, 0);
      break;
    case 1:  // BC相
      driver.setPwm(0, 2, 2);
      break;
    case 2:  // CA相
      driver.setPwm(2, 0, 2);
      break;
  }
}

// 相序交换测试
void testPhaseSwap() {
  static unsigned long last_switch = 0;
  static bool swapped = false;
  
  if (millis() - last_switch > 3000) {  // 每3秒切换一次
    swapped = !swapped;
    last_switch = millis();
    
    if (swapped) {
      // 交换相序：使用新的引脚定义
      Serial2.println("相序交换: 使用 BA-C");
      // 这里只是打印信息，实际硬件上需要交换电机线
    } else {
      Serial2.println("相序正常: 使用 ABC");
    }
  }
  
  // 持续给一个固定的两相电压
  driver.setPwm(2, 2, 0);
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
        int command = received_chars.toInt();
        
        if (command >= 0 && command <= 6) {
          test_mode = command;
          Serial2.print("设置测试模式为: ");
          Serial2.println(test_mode);
          
          // 立即应用新模式
          if (test_mode == 0) {
            driver.setPwm(0, 0, 0);
          }
        } else {
          Serial2.println("无效命令，支持0-6");
        }
      }
      
      received_chars = "";
    }
  }
}