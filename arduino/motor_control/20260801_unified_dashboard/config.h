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

// ============ 电流采样引脚(板子是双保险设计,两套独立通路)============
//
// 网表来源:Netlist_FOC_VB_SCH_1,见 hardware/FOC-VB-board/nets.md
//
// ① 低边采样(INA199A1DCKR × 3):DRV8313 PGND → 10mΩ → INA199 → STM32 ADC
//    特点:三相完整(U/V/W),适合相电流重构,但低边采样要求下桥臂导通时同步
constexpr uint8_t PIN_LS_CURRENT_U = PA6;   // LS_ADC_U (U 相低边,INA199 U7)
constexpr uint8_t PIN_LS_CURRENT_V = PA7;   // LS_ADC_V (V 相低边,INA199 U9)
constexpr uint8_t PIN_LS_CURRENT_W = PB0;   // LS_ADC_W (W 相低边,INA199 U10)
//
// ② 高边采样(INA240A2PWR × 2):电机相线 → 10mΩ → INA240 → STM32 ADC
//    特点:只有 U/W 两路(V = -(U+W) 可算),共模范围 -4V~+80V,带宽 400kHz
//    INA240 是 zero-drift 精密级,适合母线/堵转电流监测
constexpr uint8_t PIN_HS_CURRENT_U = PA0;   // ADC_U (U 相高边,INA240 U5)
constexpr uint8_t PIN_HS_CURRENT_W = PA1;   // ADC_W (W 相高边,INA240 U3)

// 兼容旧名(主代码迁移期保留,指向低边那套)
constexpr uint8_t PIN_CURRENT_U = PIN_LS_CURRENT_U;
constexpr uint8_t PIN_CURRENT_V = PIN_LS_CURRENT_V;
constexpr uint8_t PIN_CURRENT_W = PIN_LS_CURRENT_W;

// 运放参数(两套增益恰好都是 50 V/V,shunt 都是 10mΩ)
// INA199A1: gain 50 V/V,带宽 80kHz,REF = VCC/2(由分压网络给)
// INA240A2: gain 50 V/V,带宽 400kHz,REF 由 REF1/REF2 引脚配置
constexpr float SHUNT_RESISTANCE   = 0.01f;   // 采样电阻 10mΩ(两套都用同一规格)
constexpr float INA199_GAIN        = 50.0f;   // INA199A1 增益
constexpr float INA240_GAIN        = 50.0f;   // INA240A2 增益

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
constexpr float  DEFAULT_VEL_LPF_TF = 0.03f;  // 速度低通滤波时间常数 (s)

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
