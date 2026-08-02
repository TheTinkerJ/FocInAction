/**
 * commands.ino — 串口命令处理 + 监视输出
 *
 * 这个文件跟主 .ino 在同目录,Arduino IDE 会自动一起编译。
 * 把命令解析和输出逻辑放这里,主文件 setup/loop 干净。
 */

// 把 MotionControlType 枚举转字符,方便显示
char modeChar(MotionControlType m) {
  switch (m) {
    case MotionControlType::torque:   return 'T';
    case MotionControlType::velocity: return 'V';
    case MotionControlType::angle:    return 'A';
    default:                           return '?';
  }
}

// 安全切换模式:先停目标,切完再让用户重设
void switchMode(MotionControlType new_mode) {
  if (new_mode == cur_mode) {
    Serial2.println(F("[模式] 已经是这个模式了"));
    return;
  }
  // 先停驱动,防切换瞬间冲击
  target_value = 0.0f;
  motor.move(target_value);
  motor.disable();
  delay(20);
  cur_mode = motor.controller = new_mode;
  motor.enable();
  motor.move(target_value);
  Serial2.print(F("[模式] 切换到: "));
  Serial2.println(modeChar(cur_mode));
}

// 紧急停机
void emergencyStop() {
  target_value = 0.0f;
  cur_mode = motor.controller = MotionControlType::torque;
  motor.move(0.0f);
  Serial2.println(F("[!] 紧急停机(已切 torque + 目标 0)"));
}

// ============ 周期性串口输出 ============
void periodicMonitor() {
  if (millis() - last_monitor_ms < MONITOR_INTERVAL_MS) return;
  last_monitor_ms = millis();

  float tgt  = target_value;
  float ang  = motor.shaft_angle;
  float vel  = motor.shaft_velocity;
  float volt = motor.voltage.q;
  char   mc  = modeChar(cur_mode);

  if (PLOTTER_FORMAT) {
    // Serial Plotter 格式:逗号分隔,可同时画 5 条曲线
    // Plotter 会自动按列画图:模式/目标/角度/速度/电压
    Serial2.print(mc);        // 模式字符(T/V/A)— Plotter 画成阶梯线
    Serial2.print(',');
    Serial2.print(tgt, 3);
    Serial2.print(',');
    Serial2.print(ang, 3);
    Serial2.print(',');
    Serial2.print(vel, 3);
    Serial2.print(',');
    Serial2.println(volt, 3);
  } else {
    // 人读格式(给 foc_dash.py 或 Serial Monitor 看)
    Serial2.print(F("模式:"));
    Serial2.print(mc);
    Serial2.print(F(" 目标:"));
    Serial2.print(tgt, 2);
    Serial2.print(F(" 角度:"));
    Serial2.print(ang, 3);
    Serial2.print(F(" 速度:"));
    Serial2.print(vel, 3);
    Serial2.print(F(" 电压:"));
    Serial2.println(volt, 3);
  }
}

// ============ 命令解析 ============
void handleSerial() {
  while (Serial2.available()) {
    char c = Serial2.read();
    if (c == '\r') continue;          // 忽略回车
    if (c != '\n') {
      rx_buffer += c;                  // 累积字符直到换行
      if (rx_buffer.length() > 32) rx_buffer = "";  // 防溢出
      continue;
    }

    rx_buffer.trim();
    if (rx_buffer.length() == 0) continue;

    String cmd = rx_buffer;
    rx_buffer = "";

    // 取首字母判断命令(大小写区分:大写是目标值,小写是模式/PID)
    char op = cmd.charAt(0);
    String arg = cmd.substring(1);
    arg.trim();
    float val = arg.toFloat();

    switch (op) {
      // ---- 目标值 ----
      case 'T':  // 扭矩电压(V)
        if (cur_mode == MotionControlType::torque) {
          target_value = constrain(val, -VOLTAGE_LIMIT, VOLTAGE_LIMIT);
          Serial2.print(F("[目标] 扭矩=")); Serial2.println(target_value, 2);
        } else switchMode(MotionControlType::torque);
        break;
      case 'V':  // 速度
        if (cur_mode == MotionControlType::velocity) {
          target_value = val;
          Serial2.print(F("[目标] 速度=")); Serial2.println(target_value, 2);
        } else switchMode(MotionControlType::velocity);
        break;
      case 'A':  // 角度
        if (cur_mode == MotionControlType::angle) {
          target_value = val;
          Serial2.print(F("[目标] 角度=")); Serial2.println(target_value, 2);
        } else switchMode(MotionControlType::angle);
        break;

      // ---- 模式切换(不带参数)----
      case 'm':  // m T|V|A
        if (arg.length() > 0) {
          char mc = arg.charAt(0);
          if      (mc == 'T') switchMode(MotionControlType::torque);
          else if (mc == 'V') switchMode(MotionControlType::velocity);
          else if (mc == 'A') switchMode(MotionControlType::angle);
          else Serial2.println(F("[?] m 后面要 T/V/A"));
        }
        break;

      // ---- 速度环 PID(改完自动存 EEPROM,有 1s 节流)----
      case 'p':
        motor.PID_velocity.P = val;
        Serial2.print(F("[PID] 速度 P=")); Serial2.println(val, 4);
        saveVelPID(motor.PID_velocity.P, motor.PID_velocity.I, motor.PID_velocity.D);
        break;
      case 'i':
        motor.PID_velocity.I = val;
        Serial2.print(F("[PID] 速度 I=")); Serial2.println(val, 4);
        saveVelPID(motor.PID_velocity.P, motor.PID_velocity.I, motor.PID_velocity.D);
        break;
      case 'd':
        motor.PID_velocity.D = val;
        Serial2.print(F("[PID] 速度 D=")); Serial2.println(val, 4);
        saveVelPID(motor.PID_velocity.P, motor.PID_velocity.I, motor.PID_velocity.D);
        break;

      // ---- 位置环 PID ----
      case 'P':
        motor.P_angle.P = val;
        Serial2.print(F("[PID] 位置 P=")); Serial2.println(val, 4);
        saveAngP(val);
        break;

      // ---- 功能键 ----
      case 'z':  // 角度归零(把当前位置记为新零点,并保存到 EEPROM)
        sensor.update();
        motor.sensor->update();
        target_value = motor.shaft_angle;
        saveSensorOffset(motor.shaft_angle);
        Serial2.print(F("[归零] 当前角度记为新 0,已存 EEPROM:"));
        Serial2.println(motor.shaft_angle, 3);
        break;
      case 's':  // 紧急停机
        emergencyStop();
        break;
      case 'r':  // 重新 FOC 校准(清掉旧校准,重做,结果存 EEPROM)
      case 'C':
        Serial2.println(F("[校准] 清除旧校准,重新进行 FOC 校准..."));
        motor.disable();
        delay(50);
        motor.initFOC();
        motor.enable();
        // 把新校准结果存 EEPROM
        {
          int dir_val = (motor.sensor_direction == Direction::CW) ? 1 : 0;
          saveCalibration(motor.zero_electric_angle, dir_val);
        }
        Serial2.println(F("[校准] 完成,结果已存 EEPROM(下次开机跳过校准)"));
        break;
      case 'X':  // 清空 EEPROM(回到首次开机状态)
        clearConfig();
        Serial2.println(F("[EEPROM] 已清空!下次开机会用 config.h 默认值并重做校准"));
        break;
      case 'S':  // 强制保存当前所有参数
        saveVelPID(motor.PID_velocity.P, motor.PID_velocity.I, motor.PID_velocity.D);
        saveAngP(motor.P_angle.P);
        saveLimits(motor.voltage_limit, motor.velocity_limit);
        Serial2.println(F("[EEPROM] 当前所有参数已强制保存"));
        break;

      case '?':  // 状态
        printStatus();
        break;
      case 'h':  // 帮助
        printHelp();
        break;

      default:
        Serial2.print(F("[?] 未知命令: "));
        Serial2.println(cmd);
        printHelp();
        break;
    }
  }
}

// ============ 输出辅助 ============
void printBanner() {
  Serial2.println(F("===================================="));
  Serial2.println(F("  FOC 整合调试控制台 v1.0"));
  Serial2.println(F("  STM32F103 + DRV8313 + AS5600"));
  Serial2.println(F("===================================="));
  Serial2.print  (F("  极对数: "));
  Serial2.println(MOTOR_POLE_PAIRS);
  Serial2.print  (F("  电压限制: "));
  Serial2.print  (VOLTAGE_LIMIT);
  Serial2.println(F(" V"));
  Serial2.print  (F("  默认 PID(速度): P="));
  Serial2.print  (DEFAULT_VEL_P);
  Serial2.print  (F(" I="));
  Serial2.print  (DEFAULT_VEL_I);
  Serial2.print  (F(" D="));
  Serial2.println(DEFAULT_VEL_D);
  Serial2.println(F("------------------------------------"));
}

void printHelp() {
  Serial2.println(F("--- 命令帮助 ---"));
  Serial2.println(F("目标值:"));
  Serial2.println(F("  T<v>   扭矩电压(V)    例:T0.5"));
  Serial2.println(F("  V<v>   速度(rad/s)    例:V5"));
  Serial2.println(F("  A<v>   角度(rad)      例:A3.14"));
  Serial2.println(F("模式切换:"));
  Serial2.println(F("  m T|V|A   例:m V"));
  Serial2.println(F("速度环 PID(改完自动存 EEPROM):"));
  Serial2.println(F("  p<v> i<v> d<v>   例:p0.2"));
  Serial2.println(F("位置环 PID:"));
  Serial2.println(F("  P<v>   位置 P   例:P15"));
  Serial2.println(F("功能键:"));
  Serial2.println(F("  z   角度归零(存 EEPROM)"));
  Serial2.println(F("  s   紧急停机"));
  Serial2.println(F("  r/C 重新 FOC 校准(覆盖 EEPROM)"));
  Serial2.println(F("  S   强制保存所有参数到 EEPROM"));
  Serial2.println(F("  X   清空 EEPROM(恢复出厂)"));
  Serial2.println(F("  ?   打印状态"));
  Serial2.println(F("  h   本帮助"));
  Serial2.println(F("----------------"));
}

void printStatus() {
  Serial2.println(F("=== 当前状态 ==="));
  Serial2.print  (F("模式    : ")); Serial2.println(modeChar(cur_mode));
  Serial2.print  (F("目标    : ")); Serial2.println(target_value, 3);
  Serial2.print  (F("角度(rad): ")); Serial2.println(motor.shaft_angle, 3);
  Serial2.print  (F("角度(°) : ")); Serial2.println(motor.shaft_angle * 57.29578f, 1);
  Serial2.print  (F("速度    : ")); Serial2.println(motor.shaft_velocity, 3);
  Serial2.print  (F("q 电压  : ")); Serial2.println(motor.voltage.q, 3);
  Serial2.print  (F("速度PID : P=")); Serial2.print(motor.PID_velocity.P);
  Serial2.print  (F(" I="));        Serial2.print(motor.PID_velocity.I);
  Serial2.print  (F(" D="));        Serial2.println(motor.PID_velocity.D);
  Serial2.print  (F("位置P   : ")); Serial2.println(motor.P_angle.P);
  Serial2.print  (F("传感器方向: "));
  Serial2.println(motor.sensor_direction == Direction::CW ? F("CW") : F("CCW"));
  Serial2.println(F("================"));
}
