# 分阶段调试方法

## 问题分析
移除`motor.phase_resistance = 0;`后电机出现"疯狂鬼畜"现象，说明之前该设置触发了内部保护机制导致输出被钳制为0。现在真正的FOC电压开始施加，暴露了根本性配置/参数问题。

## 抖动常见根源（按概率排序）
1. 传感器方向反了或极对数不正确 → FOC反向注入，电机会用力抵消自身运动
2. 速度闭环PID太激进 + 速度估算噪声 → 积分快速冲饱和，P/I来回打架
3. 电压限制/目标速度设得过高
4. 角度测量抖动 + 没有或太小的LPF → 速度微分非常噪，闭环发疯
5. sensor.initFOC对准时没有真正旋转但仍然"判了"方向
6. 实际极对数不是7

## 调试阶段

### 阶段0：硬件安全与基线
- 确认电源电压稳定
- 临时把driver.voltage_limit和motor.voltage_limit双双降到3.0V
- 断开一切大负载

### 阶段1：仅FOC（无速度环）验证"电角度正确性"
1. 设置：
   motor.controller = MotionControlType::torque;
   motor.torque_controller = TorqueControlType::voltage;

2. loop里做简单渐变测试：
   - motor.move(0); 观察是否仍抖动
   - motor.move(0.5); 维持1-2秒，看是否平滑缓慢朝一个方向转
   - motor.move(-0.5); 是否反向平滑

3. 打印motor.sensor_direction
4. 若怀疑方向错，可强行指定方向测试
5. 如果两个方向都抖，检查极对数是否真是7

### 阶段2：仍在torque(voltage)模式下扩大测试
- 逐步把motor.voltage_limit提到4→5→6
- 在0.5/1.0/1.5/2.0V之间切换，所有切换都应"平滑"而不是"抽筋"

### 阶段3：进入开环速度模式验证惯性估算
设置：
motor.controller = MotionControlType::velocity_openloop;
观察是否顺滑持续转

### 阶段4：回到闭环FOC+角度模式
1. 恢复linkSensor+initFOC
2. 设置：
   motor.controller = MotionControlType::angle;
3. 在loop中做0↔1.0rad的方波切换

### 阶段5：再切换到速度闭环，使用最小PID
1. 参数初值（极简稳定优先）
2. 目标先用很小：T0.5(0.5rad/s)
3. 如果这一步稳定，再逐渐调整参数

## 关键现象判读表
A. 一上电(torque模式motor.move(0))就"咔咔抖" → sensor_direction错/极对数错/角度读值跳变
B. 正向电压motor.move(0.8)时只是在原地抖、没有持续转 → 电角度错
C. 小电压能转，换成负电压卡住或强抖 → 方向有问题/对准相位偏移
D. angle模式静止时微高频振动 → 磁角度噪声；增加LPF或降低P
E. velocity模式低速抖动而中高速平滑 → 速度估算噪声→需要更大的LPF
F. 速度闭环开始稳定，添加I之后缓慢幅值振荡 → I太大，积分风up

## 推荐的最小稳定代码骨架
#include <SimpleFOC.h>
#define PWM_A PA8
#define PWM_B PA9
#define PWM_C PA10
MagneticSensorI2C sensor(AS5600_I2C);
BLDCMotor motor(7);
BLDCDriver3PWM driver(PWM_A,PWM_B,PWM_C);
float target_v = 0;

void setup(){
  Serial2.begin(115200);
  sensor.init();
  motor.linkSensor(&sensor);
  driver.voltage_power_supply=12;
  driver.voltage_limit=3.0;
  driver.init();
  motor.linkDriver(&driver);
  motor.voltage_limit=3.0;

  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::voltage;

  motor.voltage_sensor_align = 2.0;
  motor.init();
  motor.initFOC();
  Serial2.println(motor.sensor_direction == Direction::CW ? "Dir=CW" : "Dir=CCW");
  Serial2.println("torque test: m<值> 例如 m0.5 / m-0.5");
}

void loop(){
  motor.loopFOC();
  motor.move(target_v);

  while(Serial2.available()){
    char c=Serial2.read();
    if(c=='m'){
      target_v = Serial2.parseFloat();
      Serial2.print("Vcmd="); Serial2.println(target_v,3);
    }
    if(c=='d'){
      motor.disable();
      motor.initFOC(0.0, motor.sensor_direction==Direction::CW?Direction::CCW:Direction::CW);
      Serial2.println("Redo FOC with flipped direction");
      motor.enable();
    }
    if(c=='v'){
      motor.controller = MotionControlType::velocity;
      motor.PID_velocity.P=0.05;
      motor.PID_velocity.I=0;
      motor.PID_velocity.D=0;
      motor.PID_velocity.limit=2.7;
      motor.LPF_velocity.Tf=0.02;
      target_v = 0;
      Serial2.println("进入速度模式，T<rad/s>");
    }
    if(c=='T'){
      target_v = Serial2.parseFloat();
      Serial2.print("Vel target="); Serial2.println(target_v);
    }
  }

  static uint32_t t=0;
  if(millis()-t>200){
    Serial2.print("mode="); Serial2.print((int)motor.controller);
    Serial2.print(" tgt="); Serial2.print(target_v,3);
    Serial2.print(" ang="); Serial2.print(motor.shaft_angle,4);
    Serial2.print(" vel="); Serial2.print(motor.shaft_velocity,3);
    Serial2.print(" Uq="); Serial2.print(motor.voltage.q,3);
    Serial2.println();
    t=millis();
  }
}