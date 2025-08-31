#include <SimpleFOC.h>

// 硬件引脚定义
#define PWM_A    PA8
#define PWM_B    PA9  
#define PWM_C    PA10
#define ENABLE   PA12

// 驱动器
BLDCDriver3PWM driver = BLDCDriver3PWM(PWM_A, PWM_B, PWM_C, ENABLE);

// 测试电压
float test_voltage = 2.0;

// 测试模式
int test_mode = 0;  // 0=停止, 1=固定电压, 2=交替相序

void setup() {
  Serial.end();
  delay(1000);
  
  Serial2.begin(115200);
  Serial2.println("=== 直接电压测试程序 ===");
  Serial2.println("发送命令:");
  Serial2.println("0 - 停止");
  Serial2.println("1 - 输出固定电压");
  Serial2.println("2 - 交替相序");
  Serial2.println("V<数值> - 设置测试电压 (例如: V3.0)");
  
  // 驱动器配置
  driver.voltage_power_supply = 12;
  driver.voltage_limit = 12;  // 不限制电压
  driver.init();
  
  Serial2.println("驱动器初始化完成");
  Serial2.println("默认测试电压: 2.0V");
}

void loop() {
  // 处理串口命令
  handleSerialCommands();
  
  // 根据测试模式执行相应操作
  switch (test_mode) {
    case 0:  // 停止
      driver.setPwm(0, 0, 0);
      break;
      
    case 1:  // 输出固定电压
      // 给AB相输出电压
      driver.setPwm(test_voltage, test_voltage, 0);
      break;
      
    case 2:  // 交替相序
      alternatePhases();
      break;
  }
  
  // 状态监控
  static unsigned long last_print = 0;
  if (millis() - last_print > 2000) {
    Serial2.print("测试模式: ");
    Serial2.print(test_mode);
    Serial2.print(", 电压: ");
    Serial2.println(test_voltage);
    last_print = millis();
  }
  
  delay(10);
}

// 交替相序测试
void alternatePhases() {
  static unsigned long last_switch = 0;
  static int phase_state = 0;
  
  if (millis() - last_switch > 1000) {  // 每秒切换一次
    phase_state = (phase_state + 1) % 3;
    last_switch = millis();
  }
  
  switch (phase_state) {
    case 0:  // AB相
      driver.setPwm(test_voltage, test_voltage, 0);
      break;
    case 1:  // BC相
      driver.setPwm(0, test_voltage, test_voltage);
      break;
    case 2:  // CA相
      driver.setPwm(test_voltage, 0, test_voltage);
      break;
  }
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
          case '0':  // 停止
            test_mode = 0;
            driver.setPwm(0, 0, 0);
            Serial2.println("停止");
            break;
            
          case '1':  // 输出固定电压
            test_mode = 1;
            Serial2.println("输出固定电压");
            break;
            
          case '2':  // 交替相序
            test_mode = 2;
            Serial2.println("交替相序测试");
            break;
            
          case 'V':  // 设置测试电压
          case 'v':
            {
              float new_voltage = received_chars.substring(1).toFloat();
              if (new_voltage > 0 && new_voltage <= 6) {
                test_voltage = new_voltage;
                Serial2.print("设置测试电压为: ");
                Serial2.print(test_voltage);
                Serial2.println("V");
              } else {
                Serial2.println("电压值应在0-6V之间");
              }
            }
            break;
            
          default:
            Serial2.println("无效命令");
            break;
        }
      }
      
      received_chars = "";
    }
  }
}