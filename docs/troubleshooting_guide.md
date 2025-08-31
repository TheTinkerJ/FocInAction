# 电机转动问题排查指南

## 一、问题定位流程（按易排查/高概率优先）

电机不动通常就四大类：
1. 角度传感器读不对（始终 0 或跳动乱）。
2. 驱动器三相没有正确输出（使能没拉高、引脚错、焊接/接线错、供电不足）。
3. FOC 初始化失败（方向识别错误、电角度没建起来、相序不匹配）。
4. 控制参数或模式不当（速度环/扭矩目标为 0，或 PID 太激进饱和，或 move() 没真正产生电压）。

我们先做最小化验证（"缩小系统"）再逐渐加回闭环。

## 二、独立验证 AS5600 读数

### （1）最小示例代码（单独文件）只读角度
手动转动电机轴，看串口输出是否 0~6.283 来回变化且连续。

```cpp
#include <Wire.h>
#define AS5600_ADDR 0x36
#define ANGLE_H 0x0E
#define ANGLE_L 0x0F

void setup(){
  Serial.begin(115200);
  Wire.begin();
}

uint16_t readRaw(){
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(ANGLE_H);
  Wire.endTransmission(false);
  Wire.requestFrom(AS5600_ADDR, 2);
  if (Wire.available()>=2){
    uint16_t h = Wire.read();
    uint16_t l = Wire.read();
    return ((h << 8) | l) & 0x0FFF; // 12bit 屏蔽
  }
  return 0;
}

void loop(){
  uint16_t raw = readRaw();
  float angle = raw * 2.0f * PI / 4096.0f;
  Serial.print(raw);
  Serial.print('\t');
  Serial.println(angle, 6);
  delay(50);
}
```

### （2）关键检查
- 手转时 raw 应该 0~4095 循环。
- 若始终一个值或随机噪声：I2C 线接反 / 没 3.3V 供电 / 没有公共地 / SDA SCL 上拉缺失 / 地址不对。

若读数正常，再接回 SimpleFOC。否则先把硬件问题解决。

## 三、用 SimpleFOC 自带 AS5600 驱动替换自定义类

SimpleFOC 已有 MagneticSensorI2C(AS5600_I2C)：
```cpp
#include <SimpleFOC.h>
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
```

在 setup():
```cpp
sensor.init();
motor.linkSensor(&sensor);
```

这样可以避免自定义类里潜在接口不完全的问题。

如果你坚持用自写类，至少要：
- 屏蔽 12bit：rawAngle &= 0x0FFF;
- 确认基类接口名字在你所用 SimpleFOC 版本里确实是 getSensorAngle()，不同版本可能是 getAngle()，一旦名字不匹配 motor.loopFOC() 得不到更新！

强烈建议先用官方类确认功能，再回退到自定义。

## 四、最小化硬件与控制：先做"开环"验证三相驱动

### （1）暂时不要 linkSensor:
先注释 motor.linkSensor(...)，并把：
```cpp
motor.controller = MotionControlType::velocity_openloop;
```

在 loop():
```cpp
motor.move(想要的速度开环，比如 10); // 单位 rad/s (开环内部转为电角速度)
```

在 setup() 里只保留：
```cpp
driver.init(); motor.linkDriver(&driver); motor.init();
```

### （2）如果仍不转：
用 torque_openloop 模式直接给电压：
```cpp
motor.controller = MotionControlType::torque;
motor.torque_controller = TorqueControlType::voltage;
loop 中：motor.move(2.0); // 2V
```
如果 2V 不转，试 3V、4V（不要超 motor.voltage_limit）。
还不转：基本就是驱动输出不对或相线/使能问题。

### （3）确认 ENABLE 引脚：
你用 BLDCDriver3PWM(PWM_A,PWM_B,PWM_C, ENABLE)；
检查：
- ENABLE 是否真的接在驱动芯片的使能脚上。
- 逻辑是高有效吗？默认 SimpleFOC 假定高有效。若你硬件是低有效，需要：
```cpp
driver.enable_active_high = false; 
driver.init();
```

### （4）确认 PWM 引脚能输出
（STM32 上 PA8/9/10 通常是 TIM1 CH1/2/3 没问题，但要确保核心板与库匹配）。

### （5）如果电机"抖动一下停"或者"嗡嗡但不旋转"：
三根相线顺序错。任意交换其中两根试。
（FOC 会在闭环里自动找方向，但开环绕组顺序错误时会表现不同。）

确保能在开环模式下（无传感器）顺畅转动（低速匀速）后，再进入闭环。

## 五、确认 FOC 初始化输出是否产生电角度扫描

恢复传感器 + FOC：
```cpp
motor.linkSensor(&sensor);
motor.init();
motor.initFOC(); // 会做对准和方向判定
```

在 initFOC 前设：
```cpp
motor.voltage_sensor_align = 3.0; // 默认太低时，小无刷有时动不了
```
（值范围：1~3V 先试 3）

如果 initFOC 日志没有表明成功/失败，可手动监控：
```cpp
Serial2.println(motor.zero_electric_angle);
Serial2.println(motor.sensor_direction == Direction::CW ? "CW":"CCW");
```

若 zero_electric_angle 一直 0 或 sensor_direction 不稳定，说明对准失败（扭矩不够或角度没变化）。

## 六、加速度环（速度闭环）前的最简单闭环转动

成功 initFOC 后，先用扭矩闭环（实际上是直接电压）测试：

```cpp
motor.controller = MotionControlType::torque;
motor.torque_controller = TorqueControlType::voltage;
loop:
motor.loopFOC();
motor.move(1.5); // 1.5V
```

确认正反向（改成 -1.5）都能稳定。

然后测试速度闭环：

```cpp
motor.controller = MotionControlType::velocity;
初始 PID 先用非常保守值：
motor.PID_velocity.P = 0.2;
motor.PID_velocity.I = 2.0;
motor.PID_velocity.D = 0;
motor.PID_velocity.output_ramp = 1000; // 不限制先
motor.PID_velocity.limit = motor.voltage_limit; // = 6 或 8
motor.LPF_velocity.Tf = 0.01;
```

目标转速先设中等：
```cpp
target_velocity = 30; // rad/s (~286RPM)，远离静摩擦区，容易收敛
```
观察 motor.shaft_velocity 是否能逼近 30。

如果能稳定，再慢慢降低目标速度测试低速性能（比如 10, 5, 2 rad/s）。

## 七、现有代码中可疑或有改进的点

1. AS5600 原始读数未屏蔽 12bit：必须 & 0x0FFF。
2. startup boost 逻辑在还没验证基本闭环前先去掉，简化。
3. phase_resistance / current_limit 在没有电流采样的 3PWM 驱动器上不要设置（无效或造成误解）。
4. PID I=8.0 太大，容易积分饱和，刚启动会顶满电压却不一定建立即时速度，从而看起来"不动"或"咔嗒一下"。
5. output_ramp=300 可能限制了上升速度，使你感觉不转（电压增长慢）。先放大或暂时去掉。
6. 状态打印：motor.voltage.q 取值依赖库版本；某些版本用 motor.Uq。确认你所用 SimpleFOC 版本字段名称，否则可能读到未初始化数据。
7. Serial.end() 放在 setup() 最开始没必要，确保没有把调试口关掉（用的是 Serial2 还好）。
8. BOOST 里 while 循环只 motor.move() 再 motor.loopFOC() 顺序反了（最好 loopFOC() 在前，然后 move() 或者两者都在循环里按：loopFOC(); move(); ）。虽然多数时间也能运行，但保持与官方示例一致更安全。
9. sensor.update() 不需要你手动调，motor.loopFOC() 会调，但前提是你的自定义类真正被当作 Sensor 正确多态调用到 getSensorAngle()。用官方 MagneticSensorI2C 可以避免这类风险。
10. 如果电机 KV=220，12V 空载最高 ~2640RPM=276rad/s，你设置 5rad/s 很慢，静摩擦 + PID 初期不够力时容易"卡"。中速先行是经验法。

## 八、推荐一份精简可验证的速度闭环示例

```cpp
#include <SimpleFOC.h>

// ---------------- 传感器 ----------------
MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);

// ---------------- 电机与驱动 ----------------
BLDCMotor motor(7);
BLDCDriver3PWM driver(PA8, PA9, PA10, PA12);

float target_velocity = 0;

void setup() {
  Serial2.begin(115200);
  sensor.init();
  motor.linkSensor(&sensor);

  driver.voltage_power_supply = 12;
  driver.voltage_limit = 6;          // 先保守
  // driver.enable_active_high = true; // 若硬件为低有效则 false
  driver.init();
  motor.linkDriver(&driver);

  motor.controller = MotionControlType::velocity;
  motor.torque_controller = TorqueControlType::voltage;

  motor.voltage_limit = 6;
  motor.PID_velocity.P = 0.25;
  motor.PID_velocity.I = 2.0;
  motor.PID_velocity.D = 0;
  motor.PID_velocity.output_ramp = 10000; // 放宽
  motor.PID_velocity.limit = motor.voltage_limit;
  motor.LPF_velocity.Tf = 0.01;

  motor.voltage_sensor_align = 3.0;  // 对准时用稍大电压

  motor.init();
  Serial2.println("Init FOC ...");
  motor.initFOC();
  Serial2.println("FOC done.");

  target_velocity = 30; // 先给一个中速
}

void loop() {
  motor.loopFOC();
  motor.move(target_velocity);

  static uint32_t t=0;
  if(millis()-t>500){
    Serial2.print("vel target=");
    Serial2.print(target_velocity);
    Serial2.print(" actual=");
    Serial2.print(motor.shaft_velocity);
    Serial2.print(" angle=");
    Serial2.println(motor.shaft_angle);
    t=millis();
  }
}
```

逐步：
1. 先不改 target，确认能稳定在 ~30rad/s。
2. 再改成 10、5、2 验证低速。
3. 如果方向相反，可设置：motor.sensor_direction = Direction::CCW;（在 initFOC 之前）或交换任意两相线重新 initFOC。

## 九、若仍不动的"快速交叉验证"清单

- 万用表测供电端在运行时是否掉压（>7V 稳定）。
- I2C SDA/SCL 拉到 3.3V（或 5V 但 AS5600 兼容）且地址扫描可发现 0x36。
- 用示波器/逻辑分析仪看三路 PWM 是否在 initFOC 时被激活（对准阶段应看到一段固定占空比）。
- 手动轻推电机轴，查看打印的角度是否实时变化（角度 OK 则传感器链路没问题）。
- 在开环 torque 模式给 3V，电机是否有吸力和尝试转动感（如果毫无反应，驱动或相线一定错）。
- 换掉你自写的 AS5600 类 → 官方 MagneticSensorI2C 后立刻成功的话，就是自定义类接口问题。

## 十、关于力矩/电流估算（供以后优化）

你的电机 KV=220 => Kt ≈ 60/(2π*220)=0.0434 N·m/A。
给 2V（假设电阻相 2.3Ω，相当线电流 ≈ 2V/2.3Ω ≈0.87A 理想）→ 理论力矩 ~0.038 N·m（>额定 0.025N·m）。无电流采样时实际电流会受 PWM、反电动势影响，估算即可。说明对准/启动时 2~3V 够了。

## 十一、下一步应该怎么做（总结）

按顺序执行：
1. 独立读 AS5600 角度，确认正常。
2. 使用 SimpleFOC 官方 MagneticSensorI2C 替换自写传感器。
3. 开环 torque_openloop 模式验证三相驱动与相线次序。
4. 提高 voltage_sensor_align 至 3V，重新 initFOC，确认 zero_electric_angle 与方向。
5. 简化 loop（去掉启动助推、PID 调整命令等），用保守 PID。
6. 先给中等目标速度 30rad/s，看能否稳定 → 逐渐降低目标。
7. 成功后再引入你的串口命令、再考虑启动助推（大多时候不需要；改良 PID 和对准电压后往往能直接起转）。

把你执行到哪一步、出现的具体串口输出（角度、速度数值）贴回来，我可以再继续细化。