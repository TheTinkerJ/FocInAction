"""
foc_autotune.py — 速度环 PID 自动调参(爬山法)

通过串口给板子发命令,实时测响应,自动找最优 PID。
跟板子的固件交互(20260801_unified_dashboard):
  - 发 "m V" 切速度模式
  - 发 "p<val>" "i<val>" "d<val>" 改 PID
  - 发 "V<val>" 设目标速度
  - 发 "s" 停机
  - 读 "T/V/A,target,angle,velocity,voltage" 格式遥测

用法:
    python foc_autotune.py              # 默认 COM5,从去年的参数起爬
    python foc_autotune.py COM7         # 指定端口
"""
import sys
import time
import json
import statistics
import serial


# ============ 调参配置 ============
PORT = "COM5"
BAUD = 115200

# 阶跃测试参数
STEP_TARGET = 5.0          # 阶跃目标速度 (rad/s)
SETTLE_TIME = 0.8          # 切新 PID 后等电机稳定时间(秒)
RECORD_TIME = 1.5          # 记录响应曲线时间(秒)
SAMPLE_HZ_EXPECTED = 50    # 板子大概 50Hz 输出

# 爬山法参数
INITIAL_P = 0.15           # 起点(去年找的最优)
INITIAL_I = 0.20
INITIAL_D = 0.00
# 每个参数的步长(爬山时每步改多少)
STEPS = {
    "p": [0.005, 0.01, 0.02, 0.05],   # 由细到粗多档
    "i": [0.01, 0.02, 0.05, 0.10],
    "d": [0.001, 0.005, 0.01],
}
MAX_ITERATIONS = 30        # 最多爬多少轮(防止死循环)
TOLERANCE = 0.02           # 评分提升小于这个就停(认为收敛了)
SAFETY_MAX_VEL = 30.0      # 安全保护:速度超过这个值视为失控,立即中止整个调参


def parse_telemetry(line: str):
    """解析 'V,5.0,1.23,4.98,0.85' 这种 Plotter 格式"""
    parts = line.strip().split(",")
    if len(parts) != 5:
        return None
    try:
        return {
            "mode": parts[0],
            "target": float(parts[1]),
            "angle": float(parts[2]),
            "velocity": float(parts[3]),
            "voltage": float(parts[4]),
        }
    except ValueError:
        return None


# ============ 板子接口 ============
class Motor:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.ser.reset_input_buffer()

    def cmd(self, s):
        self.ser.write((s + "\n").encode())
        self.ser.flush()

    def set_pid(self, p, i, d):
        self.cmd(f"p{p:.4f}")
        self.cmd(f"i{i:.4f}")
        self.cmd(f"d{d:.4f}")

    def stop(self):
        self.cmd("s")

    def set_velocity(self, v):
        self.cmd(f"V{v:.2f}")

    def read_telemetry(self, timeout=0.3):
        """读一行遥测,返回 dict 或 None"""
        t0 = time.time()
        buf = b""
        while time.time() - t0 < timeout:
            ch = self.ser.read(1)
            if ch == b"\n":
                line = buf.decode("utf-8", errors="replace").strip()
                buf = b""
                tel = parse_telemetry(line)
                if tel:
                    return tel
            elif ch:
                buf += ch
        return None

    def run_step_test(self, target=STEP_TARGET):
        """跑一次阶跃测试:从 0 跳到 target,记录响应曲线,返回评分"""
        # 1. 用 V0 停机(保持速度模式!不能用 s,固件里 s 会切回 torque)
        self.set_velocity(0.0)
        time.sleep(0.6)

        # 2. 触发阶跃前清空缓冲,丢掉所有旧遥测
        self.ser.reset_input_buffer()
        t_clear = time.time()
        while time.time() - t_clear < 0.1:
            if self.ser.in_waiting:
                self.ser.read(self.ser.in_waiting)
            else:
                break

        # 3. 触发阶跃
        self.set_velocity(target)
        t_start = time.time()

        # 4. 记录响应
        velocities = []
        runaway = False
        while time.time() - t_start < RECORD_TIME:
            tel = self.read_telemetry(timeout=0.15)
            if tel and tel.get("mode") == "V":
                velocities.append(tel["velocity"])
                # 安全保护:速度失控立即停
                if abs(tel["velocity"]) > SAFETY_MAX_VEL:
                    runaway = True
                    break

        # 5. 停机(用 V0,保持速度模式)
        self.set_velocity(0.0)
        time.sleep(0.3)

        if runaway:
            raise RuntimeError(f"速度失控!超过 {SAFETY_MAX_VEL} rad/s,已紧急停机")

        if len(velocities) < 10:
            return None, velocities
        return self._score(velocities, target), velocities

    def _score(self, velocities, target):
        """评分函数:越低越好"""
        n = len(velocities)
        # 稳态:最后 30% 数据的均值
        tail = velocities[int(n * 0.7):]
        steady = statistics.mean(tail) if tail else velocities[-1]
        steady_error = abs(steady - target)

        # 超调:最大值超出目标的比例
        peak = max(velocities)
        overshoot = max(0, peak - target * 1.05)  # 允许 5% 误差带内不算超调

        # 调节时间:进入 ±10% 误差带且不再出去的时间
        band = target * 0.10
        settle_idx = n  # 默认没收敛
        for i in range(n - 1, -1, -1):
            if abs(velocities[i] - target) > band:
                settle_idx = i + 1
                break
        settle_time = settle_idx / SAMPLE_HZ_EXPECTED  # 估算秒数

        # 综合评分(权重可调)
        score = (steady_error * 3.0       # 稳态误差最重要
                 + overshoot * 1.5        # 超调次之
                 + settle_time * 0.5)      # 调节时间再次
        return {
            "score": score,
            "steady_error": steady_error,
            "overshoot": overshoot,
            "settle_time": settle_time,
            "steady_value": steady,
        }


# ============ 爬山法主循环 ============
def hill_climb(motor):
    cur_p, cur_i, cur_d = INITIAL_P, INITIAL_I, INITIAL_D
    print(f"\n[初始] 切速度模式 + 设初始 PID(P={cur_p}, I={cur_i}, D={cur_d})")
    motor.cmd("m V")
    time.sleep(0.5)
    motor.set_pid(cur_p, cur_i, cur_d)
    time.sleep(0.3)

    print(f"[初始] 跑基线测试(阶跃到 {STEP_TARGET} rad/s)...")
    cur_score, cur_vel = motor.run_step_test()
    if cur_score is None:
        print("[!] 基线测试失败(没收到足够数据)。检查串口/板子。")
        return
    print(f"[基线] 评分={cur_score['score']:.3f}  稳态误差={cur_score['steady_error']:.3f}  "
          f"超调={cur_score['overshoot']:.3f}  调节={cur_score['settle_time']:.2f}s")

    best = {"p": cur_p, "i": cur_i, "d": cur_d, "score": cur_score["score"], "result": cur_score}

    print(f"\n[开始爬山] 最多 {MAX_ITERATIONS} 轮,评分提升 < {TOLERANCE} 时停")
    print("-" * 70)

    for it in range(1, MAX_ITERATIONS + 1):
        improved = False
        # 试每个参数 × 每个步长 × 两个方向(↑/↓)
        for param_name in ["p", "i", "d"]:
            for step in STEPS[param_name]:
                for direction in [+1, -1]:
                    # 计算新值
                    cur = {"p": cur_p, "i": cur_i, "d": cur_d}
                    new_val = cur[param_name] + direction * step
                    if new_val < 0:
                        continue  # PID 不允许负
                    cur[param_name] = new_val
                    np_, ni_, nd_ = cur["p"], cur["i"], cur["d"]

                    # 设新 PID + 测试
                    motor.set_pid(np_, ni_, nd_)
                    time.sleep(SETTLE_TIME * 0.3)  # 给点稳定时间
                    score, _ = motor.run_step_test()
                    if score is None:
                        continue

                    delta = cur_score["score"] - score["score"]
                    marker = "↓更好" if delta > TOLERANCE else ("≈持平" if abs(delta) < TOLERANCE else "↑更差")
                    print(f"  [it{it:2}] 试 {param_name}={np_:.4f}({direction:+d}×{step})  "
                          f"评分 {score['score']:.3f} (Δ{delta:+.3f}) {marker}")

                    if delta > TOLERANCE:
                        # 接受这个改进,继续从这个点爬
                        cur_p, cur_i, cur_d = np_, ni_, nd_
                        cur_score = score
                        improved = True
                        if score["score"] < best["score"]:
                            best = {"p": cur_p, "i": cur_i, "d": cur_d,
                                    "score": score["score"], "result": score}
                            print(f"         ★ 新最优!P={cur_p:.4f} I={cur_i:.4f} D={cur_d:.4f} "
                                  f"评分={score['score']:.3f}")
                        break  # 一旦改进就跳出步长循环,重新从细步长开始
                if improved:
                    break
            if improved:
                break

        if not improved:
            print(f"\n[收敛] 第 {it} 轮没有任何改进,停止爬山")
            break

    # 恢复最优参数
    print("\n" + "=" * 70)
    print(f"[完成] 最优 PID: P={best['p']:.4f}  I={best['i']:.4f}  D={best['d']:.4f}")
    print(f"       评分={best['score']:.3f}  稳态误差={best['result']['steady_error']:.3f}  "
          f"超调={best['result']['overshoot']:.3f}")
    print("[应用] 恢复最优参数 + 停机")
    motor.set_pid(best["p"], best["i"], best["d"])
    motor.stop()

    # 保存结果
    with open("autotune_result.json", "w", encoding="utf-8") as f:
        json.dump(best, f, ensure_ascii=False, indent=2)
    print("[保存] 结果已存 autotune_result.json")


# ============ 入口 ============
def main():
    # 解析参数:端口(可选,第一个非 --auto 的参数)+ --auto 标志
    args = [a for a in sys.argv[1:] if a not in ("--auto", "-y")]
    port = args[0] if args else PORT
    auto = "--auto" in sys.argv or "-y" in sys.argv  # 非交互模式,跳过 input 等待
    print(f"=" * 70)
    print(f" FOC 速度环 PID 自动调参(爬山法)")
    print(f"=" * 70)
    print(f"端口: {port} @ {BAUD}")
    print(f"阶跃目标: {STEP_TARGET} rad/s")
    print(f"起点: P={INITIAL_P} I={INITIAL_I} D={INITIAL_D}")
    print(f"⚠️  调参过程中电机会反复启停,确保自由旋转、无负载、安全")
    print(f"=" * 70)

    if not auto:
        input("\n按回车开始 > ")

    try:
        motor = Motor(port, BAUD)
        hill_climb(motor)
    except KeyboardInterrupt:
        print("\n[!] 用户中止")
        try:
            motor.stop()
        except Exception:
            pass
    except Exception as e:
        print(f"\n[错误] {e}")
        import traceback
        traceback.print_exc()


if __name__ == "__main__":
    main()
