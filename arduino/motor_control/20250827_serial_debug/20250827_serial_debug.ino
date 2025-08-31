#include <SimpleFOC.h>
#include <Wire.h>

// 电机和驱动器引脚
#define PWM_A    PA8
#define PWM_B    PA9  
#define PWM_C    PA10
#define ENABLE   PA12

// AS5600配置
#define AS5600_ADDRESS 0x36
#define AS5600_ANGLE_H 0x0E
#define AS5600_ANGLE_L 0x0F
#define AS5600_STATUS  0x0B

// 2804电机参数
#define MOTOR_POLE_PAIRS 7        // 极对数
#define MOTOR_KV 220              // KV值
#define MOTOR_RESISTANCE 2.3      // 相电阻 (Ω)
#define MOTOR_MAX_CURRENT 2.0     // 最大电流 (A)
#define MOTOR_RATED_CURRENT 0.5   // 额定电流 (A)
#define MOTOR_RATED_VOLTAGE 12.0  // 额定电压 (V)
#define MOTOR_MAX_TORQUE 0.025    // 最大扭矩 (Nm)

// AS5600传感器类
class AS5600Sensor : public Sensor {
public:
  AS5600Sensor() {}
  
  void init() override {
    Wire.begin();
    delay(100);
  }
  
  float getSensorAngle() override {
    Wire.beginTransmission(AS5600_ADDRESS);
    Wire.write(AS5600_ANGLE_H);
    Wire.endTransmission();
    
    Wire.requestFrom(AS5600_ADDRESS, 2);
    
    if (Wire.available() >= 2) {
      uint16_t rawAngle = Wire.read() << 8;
      rawAngle |= Wire.read();
      return (rawAngle * 2.0 * PI) / 4096.0;
    }
    return 0;
  }
  
  bool isConnected() {
    Wire.beginTransmission(AS5600_ADDRESS);
    Wire.write(AS5600_STATUS);
    Wire.endTransmission();
    
    Wire.requestFrom(AS5600_ADDRESS, 1);
    if (Wire.available()) {
      uint8_t status = Wire.read();
      return (status & 0x20) != 0;
    }
    return false;
  }
};

// 创建对象
BLDCMotor motor = BLDCMotor(MOTOR_POLE_PAIRS);
BLDCDriver3PWM driver = BLDCDriver3PWM(PWM_A, PWM_B, PWM_C, ENABLE);
AS5600Sensor encoder;

// 预设参数配置
struct MotorConfig {
    String name;
    float voltage_limit;
    float current_limit;
    float vel_P, vel_I, vel_D;
    float ang_P, ang_I, ang_D;
    float lpf_tf;
    String description;
};

// 针对2804电机的优化配置
MotorConfig configs[] = {
    // 配置1: 保守设置 - 适合初次测试
    {
        "SAFE", 3.0, 0.3,
        0.15, 1.0, 0.001,
        8.0, 0.2, 0.02,
        0.02,
        "安全保守设置，适合初次测试"
    },
    
    // 配置2: 标准设置 - 基于电机参数计算
    {
        "STANDARD", 4.6, 0.5,  // 电压=额定电流*电阻*2
        0.25, 2.0, 0.002,
        12.0, 0.5, 0.05,
        0.015,
        "标准设置，基于电机额定参数"
    },
    
    // 配置3: 高精度设置 - 适合精密控制
    {
        "PRECISION", 3.5, 0.4,
        0.2, 1.5, 0.001,
        15.0, 0.8, 0.08,
        0.01,
        "高精度设置，响应快，精度高"
    },
    
    // 配置4: 高速设置 - 适合快速响应
    {
        "FAST", 6.0, 0.8,
        0.4, 3.0, 0.005,
        20.0, 1.2, 0.1,
        0.02,
        "快速响应设置，适合高速应用"
    },
    
    // 配置5: 最大性能设置 - 接近电机极限
    {
        "MAX", 8.0, 1.5,  // 接近最大电流但留有余量
        0.6, 5.0, 0.01,
        25.0, 2.0, 0.15,
        0.025,
        "最大性能设置，需要良好散热"
    }
};

int current_config = 0;
float target_angle = 0;
float target_velocity = 0;
int control_mode = 0; // 0=angle, 1=velocity, 2=torque
unsigned long last_print = 0;
bool motor_enabled = false;

void setup() {
    Serial.end();
    delay(2000);
    
    Serial2.begin(115200);
    Serial2.println("=== 2804电机专用SimpleFOC控制器 ===");
    
    // 显示电机参数
    printMotorSpecs();
    
    // 初始化传感器
    encoder.init();
    delay(100);
    
    if (!encoder.isConnected()) {
        Serial2.println("警告: AS5600传感器连接异常");
        Serial2.println("请检查I2C连接 (SDA/SCL)");
    } else {
        Serial2.println("AS5600传感器连接正常");
    }
    
    // 初始化驱动器
    driver.voltage_power_supply = MOTOR_RATED_VOLTAGE;
    driver.voltage_limit = 8.0;
    
    if(!driver.init()) {
        Serial2.println("驱动器初始化失败!");
        Serial2.println("请检查PWM引脚连接");
        while(1) delay(1000);
    }
    
    Serial2.println("驱动器初始化成功");
    
    // 配置电机
    motor.linkDriver(&driver);
    motor.linkSensor(&encoder);
    
    // 应用默认配置
    applyConfig(0);
    
    // 初始化电机
    if(!motor.init()) {
        Serial2.println("电机初始化失败!");
        while(1) delay(1000);
    }
    
    Serial2.println("正在进行FOC校准...");
    motor.initFOC();
    Serial2.println("FOC校准完成");
    
    motor_enabled = true;
    
    printCommands();
    delay(1000);
}

void loop() {
    if (motor_enabled) {
        motor.loopFOC();
        
        switch(control_mode) {
            case 0: motor.move(target_angle); break;
            case 1: motor.move(target_velocity); break;
            case 2: motor.move(target_velocity); break; // torque mode uses target_velocity as torque
        }
    }
    
    handleSerialCommands();
    
    if (millis() - last_print >= 1000) {
        printStatus();
        last_print = millis();
    }
}

void printMotorSpecs() {
    Serial2.println("\n=== 2804电机规格 ===");
    Serial2.print("极对数: "); Serial2.println(MOTOR_POLE_PAIRS);
    Serial2.print("KV值: "); Serial2.println(MOTOR_KV);
    Serial2.print("相电阻: "); Serial2.print(MOTOR_RESISTANCE); Serial2.println("Ω");
    Serial2.print("额定电流: "); Serial2.print(MOTOR_RATED_CURRENT); Serial2.println("A");
    Serial2.print("最大电流: "); Serial2.print(MOTOR_MAX_CURRENT); Serial2.println("A");
    Serial2.print("额定电压: "); Serial2.print(MOTOR_RATED_VOLTAGE); Serial2.println("V");
    Serial2.print("最大扭矩: "); Serial2.print(MOTOR_MAX_TORQUE * 1000); Serial2.println("mNm");
    Serial2.println("===================");
}

void printCommands() {
    Serial2.println("\n=== 控制命令 ===");
    Serial2.println("CONFIG<0-4> - 选择预设配置");
    Serial2.println("SHOW - 显示所有配置");
    Serial2.println("INFO - 显示当前配置详情");
    Serial2.println("");
    Serial2.println("A<角度> - 角度控制 (弧度)");
    Serial2.println("AD<角度> - 角度控制 (度)");
    Serial2.println("V<速度> - 速度控制 (rad/s)");
    Serial2.println("T<力矩> - 力矩控制 (V)");
    Serial2.println("");
    Serial2.println("TEST - 自动测试序列");
    Serial2.println("CALIB - 重新校准");
    Serial2.println("STOP - 停止电机");
    Serial2.println("ENABLE/DISABLE - 使能/禁用");
    Serial2.println("================");
}

void handleSerialCommands() {
    if (Serial2.available()) {
        String command = Serial2.readStringUntil('\n');
        command.trim();
        command.toUpperCase();
        
        if (command.startsWith("CONFIG")) {
            int config_num = command.substring(6).toInt();
            if (config_num >= 0 && config_num < 5) {
                applyConfig(config_num);
                Serial2.print("已切换到配置: ");
                Serial2.println(configs[config_num].name);
            } else {
                Serial2.println("配置编号无效 (0-4)");
            }
        }
        else if (command == "SHOW") {
            showAllConfigs();
        }
        else if (command == "INFO") {
            showCurrentConfig();
        }
        else if (command.startsWith("A")) {
            target_angle = command.substring(1).toFloat();
            motor.controller = MotionControlType::angle;
            control_mode = 0;
            Serial2.print("角度控制: ");
            Serial2.print(target_angle, 3);
            Serial2.println(" rad");
        }
        else if (command.startsWith("AD")) {
            float degrees = command.substring(2).toFloat();
            target_angle = degrees * PI / 180.0;
            motor.controller = MotionControlType::angle;
            control_mode = 0;
            Serial2.print("角度控制: ");
            Serial2.print(degrees, 1);
            Serial2.print("° (");
            Serial2.print(target_angle, 3);
            Serial2.println(" rad)");
        }
        else if (command.startsWith("V")) {
            target_velocity = command.substring(1).toFloat();
            motor.controller = MotionControlType::velocity;
            control_mode = 1;
            Serial2.print("速度控制: ");
            Serial2.print(target_velocity, 2);
            Serial2.println(" rad/s");
        }
        else if (command.startsWith("T")) {
            target_velocity = command.substring(1).toFloat(); // 在力矩模式下复用
            motor.controller = MotionControlType::torque;
            control_mode = 2;
            Serial2.print("力矩控制: ");
            Serial2.print(target_velocity, 2);
            Serial2.println(" V");
        }
        else if (command == "TEST") {
            runAutoTest();
        }
        else if (command == "CALIB") {
            recalibrate();
        }
        else if (command == "STOP") {
            stopMotor();
        }
        else if (command == "ENABLE") {
            motor_enabled = true;
            Serial2.println("电机已使能");
        }
        else if (command == "DISABLE") {
            motor_enabled = false;
            Serial2.println("电机已禁用");
        }
        else if (command == "HELP") {
            printCommands();
        }
    }
}

void applyConfig(int config_index) {
    if (config_index < 0 || config_index >= 5) return;
    
    current_config = config_index;
    MotorConfig& cfg = configs[config_index];
    
    // 应用电压和电流限制
    motor.voltage_limit = cfg.voltage_limit;
    motor.current_limit = cfg.current_limit;
    motor.velocity_limit = calculateMaxVelocity(cfg.voltage_limit);
    
    // 应用PID参数
    motor.PID_velocity.P = cfg.vel_P;
    motor.PID_velocity.I = cfg.vel_I;
    motor.PID_velocity.D = cfg.vel_D;
    motor.PID_velocity.limit = cfg.voltage_limit;
    motor.PID_velocity.output_ramp = 1000;
    
    motor.P_angle.P = cfg.ang_P;
    motor.P_angle.I = cfg.ang_I;
    motor.P_angle.D = cfg.ang_D;
    motor.P_angle.limit = motor.velocity_limit;
    
    // 应用滤波器
    motor.LPF_velocity.Tf = cfg.lpf_tf;
    motor.LPF_angle.Tf = cfg.lpf_tf;
    
    // 设置控制模式
    motor.controller = MotionControlType::angle;
    control_mode = 0;
    target_angle = motor.shaft_angle;
    
    Serial2.print("已应用配置: ");
    Serial2.print(cfg.name);
    Serial2.print(" - ");
    Serial2.println(cfg.description);
}

float calculateMaxVelocity(float voltage_limit) {
    // 基于KV值和电压计算最大速度
    // max_rpm = KV * voltage_limit
    // max_rad_s = max_rpm * 2 * PI / 60
    float max_rpm = MOTOR_KV * voltage_limit;
    float max_rad_s = max_rpm * 2.0 * PI / 60.0;
    return max_rad_s * 0.8; // 留20%余量
}

void showAllConfigs() {
    Serial2.println("\n=== 可用配置 ===");
    for (int i = 0; i < 5; i++) {
        Serial2.print("CONFIG");
        Serial2.print(i);
        Serial2.print(" - ");
        Serial2.print(configs[i].name);
        Serial2.print(": ");
        Serial2.println(configs[i].description);
        Serial2.print("  电压限制: ");
        Serial2.print(configs[i].voltage_limit, 1);
        Serial2.print("V, 电流限制: ");
        Serial2.print(configs[i].current_limit, 1);
        Serial2.println("A");
    }
    Serial2.println("================");
}

void showCurrentConfig() {
    MotorConfig& cfg = configs[current_config];
    Serial2.println("\n=== 当前配置详情 ===");
    Serial2.print("配置名称: "); Serial2.println(cfg.name);
    Serial2.print("描述: "); Serial2.println(cfg.description);
    Serial2.print("电压限制: "); Serial2.print(cfg.voltage_limit, 1); Serial2.println("V");
    Serial2.print("电流限制: "); Serial2.print(cfg.current_limit, 1); Serial2.println("A");
    Serial2.print("最大速度: "); Serial2.print(motor.velocity_limit, 1); Serial2.println(" rad/s");
    Serial2.println("速度PID:");
    Serial2.print("  P="); Serial2.print(cfg.vel_P, 3);
    Serial2.print(", I="); Serial2.print(cfg.vel_I, 2);
    Serial2.print(", D="); Serial2.println(cfg.vel_D, 4);
    Serial2.println("角度PID:");
    Serial2.print("  P="); Serial2.print(cfg.ang_P, 1);
    Serial2.print(", I="); Serial2.print(cfg.ang_I, 2);
    Serial2.print(", D="); Serial2.println(cfg.ang_D, 3);
    Serial2.print("低通滤波: "); Serial2.println(cfg.lpf_tf, 4);
    Serial2.println("==================");
}

void runAutoTest() {
    Serial2.println("\n=== 自动测试序列 ===");
    Serial2.println("将测试角度控制性能");
    
    motor.controller = MotionControlType::angle;
    control_mode = 0;
    
    float test_angles[] = {0, PI/4, PI/2, PI, 3*PI/2, 2*PI, 0};
    String angle_names[] = {"0°", "45°", "90°", "180°", "270°", "360°", "0°"};
    
    for (int i = 0; i < 7; i++) {
        Serial2.print("目标: ");
        Serial2.print(angle_names[i]);
        Serial2.print(" (");
        Serial2.print(test_angles[i], 2);
        Serial2.println(" rad)");
        
        target_angle = test_angles[i];
        
        // 运行控制循环
        for (int j = 0; j < 30; j++) {
            motor.loopFOC();
            motor.move(target_angle);
            
            if (j % 10 == 0) {
                float current_deg = motor.shaft_angle * 180.0 / PI;
                float error_deg = (target_angle - motor.shaft_angle) * 180.0 / PI;
                Serial2.print("  步骤");
                Serial2.print(j/10 + 1);
                Serial2.print(": ");
                Serial2.print(current_deg, 1);
                Serial2.print("°, 误差: ");
                Serial2.print(error_deg, 1);
                Serial2.print("°, 电压: ");
                Serial2.print(motor.voltage.q, 2);
                Serial2.println("V");
            }
            
            delay(100);
        }
        
        delay(1000);
    }
    
    Serial2.println("=== 测试完成 ===");
}

void recalibrate() {
    Serial2.println("重新校准FOC...");
    motor_enabled = false;
    delay(500);
    
    motor.initFOC();
    
    motor_enabled = true;
    Serial2.println("校准完成");
}

void stopMotor() {
    target_angle = motor.shaft_angle;
    target_velocity = 0;
    Serial2.println("电机已停止");
}

void printStatus() {
    if (!motor_enabled) {
        Serial2.println("电机禁用中...");
        return;
    }
    
    String mode_str;
    switch(control_mode) {
        case 0: mode_str = "角度"; break;
        case 1: mode_str = "速度"; break;
        case 2: mode_str = "力矩"; break;
    }
    
    Serial2.print(configs[current_config].name);
    Serial2.print(" | ");
    Serial2.print(mode_str);
    Serial2.print(" | 角度: ");
    Serial2.print(motor.shaft_angle * 180.0 / PI, 1);
    Serial2.print("° | 速度: ");
    Serial2.print(motor.shaft_velocity, 2);
    Serial2.print(" | 电压: ");
    Serial2.print(motor.voltage.q, 2);
    Serial2.print("V | 电流: ");
    Serial2.print(motor.current.q, 3);
    Serial2.println("A");
}
