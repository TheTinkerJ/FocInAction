/**
 * config.h — 硬件引脚与电机参数集中配置
 *
 * 改硬件/换电机时,只动这个文件就行。
 * 所有数字都来自:
 *   - 原理图网表 (FOC_VB_SCH_1)
 *   - 电机规格书 (2804 无刷,参见 foc_history/FocInAction/docs/motor_parameters.md)
 */
#pragma once

// ============ 硬件引脚(来自网表,跟去年代码一致,勿改)============
// PWM 三相:接 DRV8313 的 IN1/IN2/IN3,用 TIM1 的 CH1/CH2/CH3
constexpr uint8_t PIN_PWM_A = PA8;   // → DRV8313 IN1 (U 相)
constexpr uint8_t PIN_PWM_B = PA9;   // → DRV8313 IN2 (V 相)
constexpr uint8_t PIN_PWM_C = PA10;  // → DRV8313 IN3 (W 相)
constexpr uint8_t PIN_ENABLE = PA12; // → DRV8313 EN1/EN2/EN3(板子三个 EN 短接共用一个 GPIO)

// AS5600 磁编码器:I2C1 (PB6=SCL, PB7=SDA),板子硬件走线固定,SimpleFOC 自动用 Wire
// 不需要显式声明引脚,MagneticSensorI2C 内部用 Wire

// ============ 电机参数(来自 motor_parameters.md)============
constexpr int    MOTOR_POLE_PAIRS = 7;        // 极对数:14 极 / 2 = 7
constexpr float  MOTOR_PHASE_RESISTANCE = 2.3f;   // 相电阻 Rs (Ω)
constexpr float  MOTOR_PHASE_INDUCTANCE = 0.0f;   // 相电感 (H),2804 这个量级一般给 0 即可
constexpr float  MOTOR_KV = 220.0f;               // KV 值,用于估算 torque_const
// SimpleFOC voltage 模式下,torque_const ≈ 1/KV (rad/s 每 V)
constexpr float  MOTOR_KV_TO_TORQUE = 1.0f / MOTOR_KV;

// ============ 电源与保护限制 ============
constexpr float  SUPPLY_VOLTAGE = 12.0f;   // DRV8313 VM 供电(电池/H2 输入)
constexpr float  VOLTAGE_LIMIT   = 6.0f;   // 相电压上限(保护电机,去年验证过 6V 安全)
constexpr float  CURRENT_LIMIT   = 0.8f;   // 电流上限 (A),电机额定 0.5A,留余量
constexpr float  VOLTAGE_SENSOR_ALIGN = 2.0f; // 校准时用的电压(别太高,防堵转发热)

// ============ PID 默认值(2026-08-02 爬山法自动调参最优组合)============
// 调参日志见 tools/autotune_result.json
// 评分 0.360,稳态误差 0.019 rad/s,调节时间 0.20s
// 这些是 velocity 模式的初值,可通过命令在线修改
constexpr float  DEFAULT_VEL_P = 0.155f;
constexpr float  DEFAULT_VEL_I = 0.20f;
constexpr float  DEFAULT_VEL_D = 0.0f;
constexpr float  DEFAULT_VEL_RAMP = 1000.0f;  // 输出变化率限幅 (V/s),防突跳
constexpr float  DEFAULT_VEL_LPF_TF = 0.01f;  // 速度低通滤波时间常数 (s)

// 位置环 PID(外环,默认保守值,需在线调)
constexpr float  DEFAULT_ANG_P = 15.0f;
constexpr float  DEFAULT_ANG_I = 0.0f;
constexpr float  DEFAULT_ANG_D = 0.0f;

// 位置模式下的速度环限幅(可被 EEPROM 覆盖)
constexpr float  DEFAULT_VELOCITY_LIMIT = 20.0f;

// ============ 串口协议配置 ============
constexpr long   SERIAL_BAUD = 115200;
// 注意:板子上 Serial = PA9/PA10(被 PWM 占了!),所以必须用 Serial2 = PA2/PA3
// 接到 CH340 的 TX/RX(H5 排针)
constexpr uint32_t MONITOR_INTERVAL_MS = 100;  // 串口监视器打印间隔(毫秒)

// ============ 调试开关 ============
constexpr bool PLOTTER_FORMAT = true;  // true = 输出逗号分隔(给 Serial Plotter 画图)
                                        // false = 输出带标签(给人看)
