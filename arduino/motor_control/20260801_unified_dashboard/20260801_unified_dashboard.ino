/**
 * 20260801_unified_dashboard.ino
 * ============================================
 * FOC 整合调试控制台 — 三模式 + 在线调参 + Plotter 友好
 *
 * 三个模式(运行时切换,不用重烧):
 *   T = torque  (扭矩/电压直控,最原始)
 *   V = velocity(速度闭环,去年已调通)
 *   A = angle   (位置闭环,在速度环外再套一层)
 *
 * 串口命令(Serial Monitor 或 foc_dash.py 都能发,以 \n 结尾):
 *   T<数值>   设目标扭矩电压(V),例:T0.5
 *   V<数值>   设目标速度(rad/s),例:V5
 *   A<数值>   设目标角度(rad),例:A3.14
 *   m T|V|A   切换模式,例:m V
 *   p<数值>   改速度环 P
 *   i<数值>   改速度环 I
 *   d<数值>   改速度环 D
 *   P<数值>   改位置环 P
 *   z         角度归零(把当前位置当 0)
 *   s         紧急停机(目标归零 + 切 torque 模式)
 *   r         重新 FOC 校准
 *   ?         打印当前所有状态
 *   h         打印帮助菜单
 *
 * 串口输出两种格式(config.h 的 PLOTTER_FORMAT 控制):
 *   - Plotter 模式:"模式,目标,角度,速度,电压\n"(逗号分隔,Serial Plotter 直接画 5 条线)
 *   - 文本模式:  "模式:V 目标:5.00 角度:1.23 速度:4.98 电压:0.85"(带标签,人读)
 *
 * 硬件:STM32F103C8T6 + DRV8313 + AS5600(参见 config.h 引脚定义)
 * 库:SimpleFOC 2.4.0
 */

#include <SimpleFOC.h>
#include "config.h"
#include "storage.h"
#include "serial2_reg.h"
#include "stm32f1xx.h"

// 用寄存器版 USART2 替换 stm32duino HardwareSerial 的 Serial2
#define Serial2 Serial2Reg
Usart2RegClass Serial2Reg;
// 注:USART2 中断向量通过 NVIC_SetVector 动态注册(serial2_reg.h),
// 需要先把向量表复制到 RAM(SCB->VTOR 重定位),否则 SetVector 无效

// ============ 全局对象 ============
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
BLDCMotor         motor  = BLDCMotor(MOTOR_POLE_PAIRS);
BLDCDriver3PWM    driver = BLDCDriver3PWM(PIN_PWM_A, PIN_PWM_B, PIN_PWM_C, PIN_ENABLE);

// ============ 运行时状态 ============
MotionControlType cur_mode = MotionControlType::torque;
float target_value = 0.0f;       // 当前目标(扭矩/速度/角度,取决于模式)
String rx_buffer;                // 串口接收缓冲
unsigned long last_monitor_ms = 0;

// ============ INA240 高边电流采样(纯 ADC,绕开 SimpleFOC)============
// 实际焊接的是 U3 (W相,PA1) + U5 (U相,PA0)。低边 INA199 × 3 未焊,别读。
//
// 信号链:Vout = VREF + I × R_shunt × Gain = VREF + I × 0.5 (V/A)
//   反推:I = (Vout - VREF) / 0.5
//   VREF 由 REF1/REF2 引脚网络决定,开机静止时测出来当参考(避开 VCC 偏离 3.3V 的误差)
//
// 不参与电机控制,纯监测:零电流校验、堵转/过流告警、电流曲线可视化
// 用 analogRead,不碰 TIM1/PWM,绝对安全
constexpr float CUR_ADC_VREF     = 3.3f;
constexpr float CUR_ADC_MAX      = 4095.0f;
constexpr float CUR_V_PER_AMP    = 0.5f;       // V/A = R_shunt × Gain = 0.01 × 50
constexpr int   CUR_AVG_SAMPLES  = 4;          // 每相采样次数(平均去噪)

float ina240_ref_u = 1.65f;   // U 相 INA240 零电流参考电压(开机实测覆盖)
float ina240_ref_w = 1.65f;   // W 相
float cur_u_amp = 0.0f;       // 最近一次 U 相电流读数(A)
float cur_w_amp = 0.0f;       // 最近一次 W 相电流读数(A)

// 读单相 INA240 电流(A),内部平均 CUR_AVG_SAMPLES 次
float readIna240Current(uint8_t pin, float ref_v) {
  uint32_t acc = 0;
  for (int i = 0; i < CUR_AVG_SAMPLES; i++) acc += analogRead(pin);
  float v = (acc / CUR_AVG_SAMPLES) * CUR_ADC_VREF / CUR_ADC_MAX;
  return (v - ref_v) / CUR_V_PER_AMP;
}

// 开机校准 INA240 零电流参考:此时电机静止(target=0),采 N 次求平均当成 VREF
// 必须在 motor.initFOC() 之后调(确保 DRV8313 已 enable,但 target=0 电机不动)
void calibrateIna240Ref() {
  constexpr int N = 500;
  uint32_t acc_u = 0, acc_w = 0;
  for (int i = 0; i < N; i++) {
    acc_u += analogRead(PIN_HS_CURRENT_U);
    acc_w += analogRead(PIN_HS_CURRENT_W);
    delayMicroseconds(200);
  }
  ina240_ref_u = (float)acc_u / N * CUR_ADC_VREF / CUR_ADC_MAX;
  ina240_ref_w = (float)acc_w / N * CUR_ADC_VREF / CUR_ADC_MAX;
}

// ============ setup ============
void setup() {
  // 寄存器版 USART2 初始化(不依赖 HardwareSerial,避免 2.9.0 的 Serial2 不工作问题)
  // 注意:不再调 Serial.end(),因为我们完全不用 HardwareSerial,USART1 默认就是关闭状态
  delay(200);
  Serial2.begin(SERIAL_BAUD);
  Serial2.println();
  printBanner();

  // ---- 编码器 ----
  sensor.init();
  motor.linkSensor(&sensor);

  // ---- 驱动器 ----
  driver.voltage_power_supply = SUPPLY_VOLTAGE;
  driver.voltage_limit        = VOLTAGE_LIMIT;
  driver.init();
  driver.enable();
  motor.linkDriver(&driver);

  // ---- 电机参数 ----
  motor.voltage_limit = VOLTAGE_LIMIT;
  motor.current_limit = CURRENT_LIMIT;
  motor.voltage_sensor_align = VOLTAGE_SENSOR_ALIGN;
  // KV 反推力矩常数(只在 torque=voltage 模式下有意义)
  motor.KV_rating = MOTOR_KV;
  motor.phase_resistance = MOTOR_PHASE_RESISTANCE;
  if (MOTOR_PHASE_INDUCTANCE > 0.0f) {
    motor.phase_inductance = MOTOR_PHASE_INDUCTANCE;
  }

  // ---- 控制模式 + PID 初值 ----
  cur_mode = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::voltage;
  motor.controller        = cur_mode;

  // 先用 config.h 默认值,稍后若 EEPROM 有效则覆盖
  motor.PID_velocity.P       = DEFAULT_VEL_P;
  motor.PID_velocity.I       = DEFAULT_VEL_I;
  motor.PID_velocity.D       = DEFAULT_VEL_D;
  motor.PID_velocity.output_ramp = DEFAULT_VEL_RAMP;
  motor.PID_velocity.limit   = VOLTAGE_LIMIT;
  motor.LPF_velocity.Tf      = DEFAULT_VEL_LPF_TF;

  motor.P_angle.P            = DEFAULT_ANG_P;
  motor.P_angle.I            = DEFAULT_ANG_I;
  motor.P_angle.D            = DEFAULT_ANG_D;
  motor.velocity_limit       = DEFAULT_VELOCITY_LIMIT;

  // ---- 读 EEPROM,如果有效就覆盖默认值 ----
  FocConfig cfg = loadConfig();
  if (cfg.valid) {
    Serial2.println(F("[setup] 读到 EEPROM 配置:"));
    if (cfg.vel_p != DEFAULT_VEL_P || cfg.vel_i != DEFAULT_VEL_I || cfg.vel_d != DEFAULT_VEL_D) {
      motor.PID_velocity.P = cfg.vel_p;
      motor.PID_velocity.I = cfg.vel_i;
      motor.PID_velocity.D = cfg.vel_d;
      Serial2.print(F("  PID: P=")); Serial2.print(cfg.vel_p, 4);
      Serial2.print(F(" I="));        Serial2.print(cfg.vel_i, 4);
      Serial2.print(F(" D="));        Serial2.println(cfg.vel_d, 4);
    }
    if (cfg.ang_p > 0) motor.P_angle.P = cfg.ang_p;
    if (cfg.voltage_limit > 0.5f) {
      motor.voltage_limit = cfg.voltage_limit;
      motor.PID_velocity.limit = cfg.voltage_limit;
    }
    if (cfg.velocity_limit > 0.1f) motor.velocity_limit = cfg.velocity_limit;
    if (cfg.lpf_tf > 0.001f) {
      motor.LPF_velocity.Tf = cfg.lpf_tf;
      Serial2.print(F("  速度滤波 Tf: ")); Serial2.println(cfg.lpf_tf, 4);
    }
    if (cfg.have_offset) {
      Serial2.print(F("  机械零点 offset: ")); Serial2.println(cfg.sensor_offset, 3);
    }
  } else {
    Serial2.println(F("[setup] EEPROM 未初始化,用 config.h 默认值"));
  }

  // ---- 初始化电机 ----
  Serial2.println(F("[setup] 初始化电机..."));
  motor.init();

  // ---- FOC 校准:EEPROM 有有效校准就直接用,跳过(开机不抖动)----
  if (cfg.have_calib && cfg.zero_electric_angle > 0) {
    Serial2.println(F("[setup] 用 EEPROM 存的校准,跳过 initFOC(开机即用)..."));
    motor.zero_electric_angle = cfg.zero_electric_angle;
    motor.sensor_direction = (cfg.sensor_direction == 1) ? Direction::CW : Direction::CCW;
    Serial2.print(F("  zero_electric_angle: ")); Serial2.println(motor.zero_electric_angle, 2);
    Serial2.print(F("  sensor_direction: "));
    Serial2.println(motor.sensor_direction == Direction::CW ? F("CW") : F("CCW"));
  } else {
    Serial2.println(F("[setup] 首次开机,执行 FOC 校准(电机会微动)..."));
    motor.initFOC();
    // 校准结果存 EEPROM(下次开机跳过)
    int dir_val = (motor.sensor_direction == Direction::CW) ? 1 : 0;
    saveCalibration(motor.zero_electric_angle, dir_val);
    Serial2.println(F("[setup] 校准结果已存 EEPROM"));
  }

  // ---- 校准 INA240 零电流参考(此时电机静止,刚好是零电流状态)----
  Serial2.println(F("[setup] 校准 INA240 零电流(PA0=U, PA1=W)..."));
  calibrateIna240Ref();
  Serial2.print(F("  REF_U=")); Serial2.print(ina240_ref_u, 3);
  Serial2.print(F("V  REF_W=")); Serial2.print(ina240_ref_w, 3); Serial2.println(F("V"));
  // 立即读一次验证(校准后应接近 0)
  cur_u_amp = readIna240Current(PIN_HS_CURRENT_U, ina240_ref_u);
  cur_w_amp = readIna240Current(PIN_HS_CURRENT_W, ina240_ref_w);
  Serial2.print(F("  零电流校验: U=")); Serial2.print(cur_u_amp, 3);
  Serial2.print(F("A W=")); Serial2.print(cur_w_amp, 3); Serial2.println(F("A"));

  Serial2.println(F("[setup] 完成!发 'h' 看帮助。"));
  Serial2.println(F("------------------------------------"));
}

// ============ loop ============
void loop() {
  // ⚠️ 寄存器版 USART2 没有中断,必须在 loop 里频繁轮询 RXNE
  // 否则多字节命令(如 "m V\n")会因为 loopFOC 耗时 > 87μs 丢字节
  // 把 handleSerial 放最前面,每次 loop 优先消费串口数据
  handleSerial();

  // SimpleFOC 要求这两个尽量快地循环(loopFOC 必须 > 1kHz)
  motor.loopFOC();
  motor.move(target_value);

  periodicMonitor();
}

// ============ 串口命令处理(在 commands.ino 里实现)============
// Arduino IDE 多 .ino 文件按字母序拼接,commands.ino 在主文件之前(c<2),
// 所以 commands.ino 里定义的函数主文件能直接用,无需前置声明。
// 这里列出函数清单,仅作可读性提示。
//   handleSerial()  periodicMonitor()  printBanner()  printHelp()
//   printStatus()   emergencyStop()    switchMode(MotionControlType)
