/**
 * storage.h — FOC 校准与参数的 EEPROM 持久化
 *
 * STM32F1 没有独立 EEPROM,这里用 STM32duino 自带的 EEPROM 库(底层用
 * Flash 最后两页模拟)。容量 1KB,擦写寿命 ~10000 次,够日常调参用。
 *
 * 内存布局(地址 → 内容):
 *   0  | 魔数 0xDEADBEEF(uint32)        ← 判断是否首次开机
 *   4  | 版本号(uint16)                 ← 以后格式改了用这个兼容
 *   6  | 保留(uint16)
 *   8  | zero_electric_angle(float)     ← FOC 校准结果
 *  12 | sensor_direction(int8)          ← 0=CCW 1=CW
 *  15 | sensor_offset(float)            ← AS5600 机械零点(rad)
 *  20 | vel_p(float)
 *  24 | vel_i(float)
 *  28 | vel_d(float)
 *  32 | ang_p(float)
 *  36 | voltage_limit(float)
 *  40 | velocity_limit(float)
 *  44 | flags(uint8)                    ← bit0: 有校准;bit1: 有机械零点
 *
 * 节流保护:同类参数 1 秒内最多写一次,避免滑块拖动狂写 Flash。
 */
#pragma once

#include <EEPROM.h>
#include "config.h"

#define EE_MAGIC        0xDEADBEEFu
#define EE_VERSION      1
#define EE_ADDR_MAGIC   0
#define EE_ADDR_VERSION 4
#define EE_ADDR_ZERO_E  8
#define EE_ADDR_DIR     12
#define EE_ADDR_OFFSET  15
#define EE_ADDR_VEL_P   20
#define EE_ADDR_VEL_I   24
#define EE_ADDR_VEL_D   28
#define EE_ADDR_ANG_P   32
#define EE_ADDR_VOLT_L  36
#define EE_ADDR_VEL_L   40
#define EE_ADDR_LPF_TF  44   // 速度低通滤波时间常数(float, 4字节)
#define EE_ADDR_FLAGS   48

// flags 位定义
#define FLAG_HAVE_CALIB   0x01   // bit0: 有 FOC 校准
#define FLAG_HAVE_OFFSET  0x02   // bit1: 有机械零点

struct FocConfig {
  bool valid;                  // EEPROM 是否有有效配置(魔数对得上)
  bool have_calib;             // 有 FOC 校准结果?
  bool have_offset;            // 有机械零点?
  float zero_electric_angle;
  int8_t sensor_direction;     // 0=CCW 1=CW(对应 SimpleFOC Direction 枚举)
  float sensor_offset;
  float vel_p, vel_i, vel_d;
  float ang_p;
  float voltage_limit;
  float velocity_limit;
  float lpf_tf;   // 速度低通滤波时间常数
};

// ---- 节流时间戳(每个参数独立,避免滑块拖动狂写)----
static uint32_t last_write_vel_pid = 0;
static uint32_t last_write_calib = 0;
static uint32_t last_write_offset = 0;
static uint32_t last_write_limits = 0;
static const uint32_t THROTTLE_MS = 1000;  // 1 秒节流

// ============ 读 ============
inline FocConfig loadConfig() {
  FocConfig cfg = {};
  // STM32duino 的 EEPROM 不需要 init,首次 read 自动初始化
  uint32_t magic = EEPROM.read(EE_ADDR_MAGIC);
  // EEPROM.read 只读 1 字节,4 字节魔数要拼
  magic = ((uint32_t)EEPROM.read(EE_ADDR_MAGIC)      |
           ((uint32_t)EEPROM.read(EE_ADDR_MAGIC + 1) << 8) |
           ((uint32_t)EEPROM.read(EE_ADDR_MAGIC + 2) << 16) |
           ((uint32_t)EEPROM.read(EE_ADDR_MAGIC + 3) << 24));

  if (magic != EE_MAGIC) {
    cfg.valid = false;
    return cfg;  // 首次开机或被清空,用 config.h 默认值
  }
  cfg.valid = true;
  uint8_t flags = EEPROM.read(EE_ADDR_FLAGS);
  cfg.have_calib  = flags & FLAG_HAVE_CALIB;
  cfg.have_offset = flags & FLAG_HAVE_OFFSET;

  // 浮点读出(逐字节)
  auto readFloat = [](int addr) -> float {
    uint8_t* p = (uint8_t*)&addr; (void)p;
    union { float f; uint8_t b[4]; } u;
    for (int i = 0; i < 4; i++) u.b[i] = EEPROM.read(addr + i);
    return u.f;
  };

  cfg.zero_electric_angle = readFloat(EE_ADDR_ZERO_E);
  cfg.sensor_direction = (int8_t)EEPROM.read(EE_ADDR_DIR);
  cfg.sensor_offset = readFloat(EE_ADDR_OFFSET);
  cfg.vel_p = readFloat(EE_ADDR_VEL_P);
  cfg.vel_i = readFloat(EE_ADDR_VEL_I);
  cfg.vel_d = readFloat(EE_ADDR_VEL_D);
  cfg.ang_p = readFloat(EE_ADDR_ANG_P);
  cfg.voltage_limit = readFloat(EE_ADDR_VOLT_L);
  cfg.velocity_limit = readFloat(EE_ADDR_VEL_L);
  cfg.lpf_tf = readFloat(EE_ADDR_LPF_TF);

  // 严格合理性检查:用 isfinite 拦截 NaN/inf + 范围过滤
  // 注意:首次开机 EEPROM 全 0xFF,读出的浮点往往是 NaN,必须兜底
  auto valid = [](float v, float lo, float hi) -> bool {
    return isfinite(v) && v >= lo && v <= hi;
  };
  if (!valid(cfg.zero_electric_angle, 0.1f, 6.283f)) cfg.have_calib = false;
  if (!valid(cfg.sensor_offset, -100, 100)) cfg.have_offset = false;
  if (!valid(cfg.vel_p, 0, 10))   cfg.vel_p = DEFAULT_VEL_P;
  if (!valid(cfg.vel_i, 0, 10))   cfg.vel_i = DEFAULT_VEL_I;
  if (!valid(cfg.vel_d, 0, 10))   cfg.vel_d = DEFAULT_VEL_D;
  if (!valid(cfg.ang_p, 0, 1000)) cfg.ang_p = DEFAULT_ANG_P;
  if (!valid(cfg.voltage_limit, 0.5f, SUPPLY_VOLTAGE)) cfg.voltage_limit = VOLTAGE_LIMIT;
  if (!valid(cfg.velocity_limit, 0.1f, 1000)) cfg.velocity_limit = DEFAULT_VELOCITY_LIMIT;
  if (!valid(cfg.lpf_tf, 0.001f, 1.0f)) cfg.lpf_tf = DEFAULT_VEL_LPF_TF;
  return cfg;
}

// ============ 写(底层,带节流)============
inline void writeFloat(int addr, float f) {
  union { float f; uint8_t b[4]; } u;
  u.f = f;
  for (int i = 0; i < 4; i++) EEPROM.write(addr + i, u.b[i]);
}

inline void writeMagicAndVersion() {
  EEPROM.write(EE_ADDR_MAGIC,     (uint8_t)(EE_MAGIC & 0xFF));
  EEPROM.write(EE_ADDR_MAGIC + 1, (uint8_t)((EE_MAGIC >> 8) & 0xFF));
  EEPROM.write(EE_ADDR_MAGIC + 2, (uint8_t)((EE_MAGIC >> 16) & 0xFF));
  EEPROM.write(EE_ADDR_MAGIC + 3, (uint8_t)((EE_MAGIC >> 24) & 0xFF));
  EEPROM.write(EE_ADDR_VERSION, EE_VERSION);
  EEPROM.write(EE_ADDR_VERSION + 1, 0);
}

// ============ 各类参数的保存 API(对外)============

// 保存 FOC 校准结果(节流 1s)
inline void saveCalibration(float zero_e, int direction) {
  uint32_t now = millis();
  if (now - last_write_calib < THROTTLE_MS) return;
  last_write_calib = now;

  writeFloat(EE_ADDR_ZERO_E, zero_e);
  EEPROM.write(EE_ADDR_DIR, (uint8_t)direction);
  uint8_t flags = EEPROM.read(EE_ADDR_FLAGS);
  flags |= FLAG_HAVE_CALIB;
  EEPROM.write(EE_ADDR_FLAGS, flags);
  writeMagicAndVersion();
}

// 保存机械零点
inline void saveSensorOffset(float offset) {
  uint32_t now = millis();
  if (now - last_write_offset < THROTTLE_MS) return;
  last_write_offset = now;

  writeFloat(EE_ADDR_OFFSET, offset);
  uint8_t flags = EEPROM.read(EE_ADDR_FLAGS);
  flags |= FLAG_HAVE_OFFSET;
  EEPROM.write(EE_ADDR_FLAGS, flags);
  writeMagicAndVersion();
}

// 保存速度环 PID(节流 1s)
inline void saveVelPID(float p, float i, float d) {
  uint32_t now = millis();
  if (now - last_write_vel_pid < THROTTLE_MS) return;
  last_write_vel_pid = now;

  writeFloat(EE_ADDR_VEL_P, p);
  writeFloat(EE_ADDR_VEL_I, i);
  writeFloat(EE_ADDR_VEL_D, d);
  writeMagicAndVersion();
}

// 保存位置环 P
inline void saveAngP(float p) {
  writeFloat(EE_ADDR_ANG_P, p);
  writeMagicAndVersion();
}

// 保存限幅参数
inline void saveLimits(float vlimit, float vel_limit) {
  uint32_t now = millis();
  if (now - last_write_limits < THROTTLE_MS) return;
  last_write_limits = now;
  writeFloat(EE_ADDR_VOLT_L, vlimit);
  writeFloat(EE_ADDR_VEL_L, vel_limit);
  writeMagicAndVersion();
}

// 保存速度低通滤波时间常数(节流 1s)
inline void saveLPFTf(float tf) {
  uint32_t now = millis();
  if (now - last_write_limits < THROTTLE_MS) return;
  last_write_limits = now;
  writeFloat(EE_ADDR_LPF_TF, tf);
  writeMagicAndVersion();
}

// 清空(回到首次开机状态)
inline void clearConfig() {
  EEPROM.write(EE_ADDR_MAGIC, 0);
  EEPROM.write(EE_ADDR_MAGIC + 1, 0);
  EEPROM.write(EE_ADDR_MAGIC + 2, 0);
  EEPROM.write(EE_ADDR_MAGIC + 3, 0);
  EEPROM.write(EE_ADDR_FLAGS, 0);
}
