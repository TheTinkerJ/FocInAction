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

// 自动调参相关变量
float target_velocity = 2.0;  // 目标速度 rad/s
float test_p = 0.05;          // 初始P值
float test_i = 0.0;           // 初始I值
float test_d = 0.0;           // 初始D值
int tuning_stage = 0;         // 调参阶段
unsigned long stage_start_time = 0;
bool tuning_complete = false;
bool tuning_paused = false;

// 性能评估变量
float velocity_error_sum = 0;
int velocity_sample_count = 0;
float max_overshoot = 0;
float steady_state_error = 0;
float best_error = 9999.0;
float best_p = 0.05;
float best_i = 0;
float best_d = 0;

// 参数搜索范围
float p_values[] = {0.02, 0.05, 0.08, 0.1, 0.15, 0.2};
float i_values[] = {0.0, 0.05, 0.1, 0.15, 0.2, 0.3};
float d_values[] = {0.0, 0.001, 0.005, 0.01, 0.02};
int p_index = 0;
int i_index = 0;
int d_index = 0;

void setup() {
  Serial.end();
  delay(1000);
  
  Serial2.begin(115200);
  Serial2.println("=== FOC改进型自动参数调优程序 ===");
  
  // 初始化传感器
  sensor.init();
  motor.linkSensor(&sensor);
  
  // 驱动器配置
  driver.voltage_power_supply = 12;
  driver.voltage_limit = 6.0;  // 适中电压限制
  driver.init();
  driver.enable();
  motor.linkDriver(&driver);
  
  // 电机参数配置
  motor.voltage_limit = 6.0;
  motor.controller = MotionControlType::velocity;
  motor.torque_controller = TorqueControlType::voltage;
  
  // 初始PID参数
  motor.PID_velocity.P = test_p;
  motor.PID_velocity.I = test_i;
  motor.PID_velocity.D = test_d;
  motor.PID_velocity.limit = 5.5;
  motor.LPF_velocity.Tf = 0.01;
  
  // 初始化电机
  motor.init();
  motor.initFOC();
  
  Serial2.println("FOC初始化完成");
  Serial2.println("开始改进型自动参数调优...");
  Serial2.println("调优过程将系统性地搜索P、I、D参数空间");
  Serial2.println("请确保电机可以自由旋转且无负载");
  Serial2.println("发送 's' 暂停/继续调优，发送 'r' 重新开始");
  
  // 开始第一个调优阶段
  startImprovedTuningStage();
}

void loop() {
  // FOC算法执行
  motor.loopFOC();
  
  // 速度控制
  if (!tuning_complete && !tuning_paused) {
    motor.move(target_velocity);
  } else {
    motor.move(0);  // 调优暂停或完成后停止电机
  }
  
  // 调优过程控制
  if (!tuning_complete && !tuning_paused) {
    runImprovedTuningStage();
  }
  
  // 串口命令处理
  handleSerialCommands();
  
  // 状态监控
  static unsigned long last_print = 0;
  if (millis() - last_print > 500) {
    if (!tuning_complete && !tuning_paused) {
      Serial2.print("阶段: ");
      Serial2.print(tuning_stage);
      Serial2.print(", P: ");
      Serial2.print(motor.PID_velocity.P, 4);
      Serial2.print(", I: ");
      Serial2.print(motor.PID_velocity.I, 4);
      Serial2.print(", D: ");
      Serial2.print(motor.PID_velocity.D, 4);
    } else if (tuning_paused) {
      Serial2.print("已暂停, ");
    }
    Serial2.print(", 目标: ");
    Serial2.print(target_velocity, 2);
    Serial2.print(", 实际: ");
    Serial2.print(motor.shaft_velocity, 2);
    Serial2.print(", 电压: ");
    Serial2.println(motor.voltage.q, 2);
    last_print = millis();
  }
}

// 开始新的调优阶段
void startImprovedTuningStage() {
  stage_start_time = millis();
  velocity_error_sum = 0;
  velocity_sample_count = 0;
  max_overshoot = 0;
  
  // 根据索引设置PID参数
  if (tuning_stage < sizeof(p_values)/sizeof(p_values[0]) * sizeof(i_values)/sizeof(i_values[0]) * sizeof(d_values)/sizeof(d_values[0])) {
    // 计算当前参数组合
    p_index = tuning_stage % (sizeof(p_values)/sizeof(p_values[0]));
    int temp = tuning_stage / (sizeof(p_values)/sizeof(p_values[0]));
    i_index = temp % (sizeof(i_values)/sizeof(i_values[0]));
    d_index = temp / (sizeof(i_values)/sizeof(i_values[0]));
    
    test_p = p_values[p_index];
    test_i = i_values[i_index];
    test_d = d_values[d_index];
    
    Serial2.print("=== 阶段 ");
    Serial2.print(tuning_stage);
    Serial2.print(": P=");
    Serial2.print(test_p, 4);
    Serial2.print(", I=");
    Serial2.print(test_i, 4);
    Serial2.print(", D=");
    Serial2.print(test_d, 4);
    Serial2.println(" ===");
  } else {
    // 调优完成
    tuning_complete = true;
    Serial2.println("=== 自动调优完成 ===");
    Serial2.print("最佳参数: P=");
    Serial2.print(best_p, 4);
    Serial2.print(", I=");
    Serial2.print(best_i, 4);
    Serial2.print(", D=");
    Serial2.println(best_d, 4);
    Serial2.print("最佳误差: ");
    Serial2.println(best_error, 4);
    return;
  }
  
  // 应用新的PID参数
  motor.PID_velocity.P = test_p;
  motor.PID_velocity.I = test_i;
  motor.PID_velocity.D = test_d;
}

// 运行当前调优阶段
void runImprovedTuningStage() {
  // 收集性能数据 (前2秒用于稳定，后5秒用于评估)
  if (millis() - stage_start_time > 2000 && millis() - stage_start_time <= 7000) {
    float error = abs(target_velocity - motor.shaft_velocity);
    velocity_error_sum += error;
    velocity_sample_count++;
    
    // 记录超调量
    if (motor.shaft_velocity > target_velocity) {
      float overshoot = motor.shaft_velocity - target_velocity;
      if (overshoot > max_overshoot) {
        max_overshoot = overshoot;
      }
    }
  }
  
  // 阶段持续7秒后进入下一阶段
  if (millis() - stage_start_time > 7000) {
    // 计算稳态误差
    if (velocity_sample_count > 0) {
      steady_state_error = velocity_error_sum / velocity_sample_count;
      
      // 综合评分 (考虑稳态误差和超调)
      float score = steady_state_error + max_overshoot * 0.5;
      
      // 更新最佳参数
      if (score < best_error) {
        best_error = score;
        best_p = test_p;
        best_i = test_i;
        best_d = test_d;
        
        Serial2.print(">>> 新最佳参数: P=");
        Serial2.print(best_p, 4);
        Serial2.print(", I=");
        Serial2.print(best_i, 4);
        Serial2.print(", D=");
        Serial2.print(best_d, 4);
        Serial2.print(", 评分=");
        Serial2.println(best_error, 4);
      }
    }
    
    // 打印阶段结果
    Serial2.print("阶段 ");
    Serial2.print(tuning_stage);
    Serial2.print(" 结果: 平均误差=");
    Serial2.print(steady_state_error, 4);
    Serial2.print(", 最大超调=");
    Serial2.print(max_overshoot, 4);
    Serial2.print(", 评分=");
    Serial2.println(steady_state_error + max_overshoot * 0.5, 4);
    
    // 进入下一阶段
    tuning_stage++;
    startImprovedTuningStage();
  }
  
  // 检测不稳定情况 (速度过大或电压饱和)
  if (abs(motor.shaft_velocity) > target_velocity * 5 || abs(motor.voltage.q) > motor.voltage_limit * 0.98) {
    Serial2.print("阶段 ");
    Serial2.print(tuning_stage);
    Serial2.println(" 检测到严重不稳定，跳过此参数组合");
    
    // 记录较差的评分
    float penalty_score = 999.0;
    if (penalty_score < best_error) {
      best_error = penalty_score;
      best_p = test_p;
      best_i = test_i;
      best_d = test_d;
    }
    
    // 进入下一阶段
    tuning_stage++;
    startImprovedTuningStage();
  }
}

// 串口命令处理
void handleSerialCommands() {
  while (Serial2.available()) {
    char c = Serial2.read();
    
    switch (c) {
      case 's':
      case 'S':
        tuning_paused = !tuning_paused;
        Serial2.print("调优");
        Serial2.println(tuning_paused ? "已暂停" : "已继续");
        break;
        
      case 'r':
      case 'R':
        tuning_stage = 0;
        tuning_complete = false;
        tuning_paused = false;
        best_error = 9999.0;
        Serial2.println("重新开始调优");
        startImprovedTuningStage();
        break;
        
      case 'b':
      case 'B':
        Serial2.print("当前最佳参数: P=");
        Serial2.print(best_p, 4);
        Serial2.print(", I=");
        Serial2.print(best_i, 4);
        Serial2.print(", D=");
        Serial2.print(best_d, 4);
        Serial2.print(", 误差=");
        Serial2.println(best_error, 4);
        break;
    }
  }
}