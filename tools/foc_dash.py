#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
FOC 实时调试控制台
==================
直连 FOC 板子的串口(COM5@115200),实时显示电机数据 + 键盘发命令。

布局:
  左上:角度(实时曲线)    左下:速度(实时曲线)
  右上:电压/目标值面板    右下:命令帮助 + 状态栏

操作(窗口获得焦点时按键,不用回车):
  ↑/↓     加速/减速(扭矩模式下调电压 ±0.1V,速度模式下调速度 ±1 rad/s)
  Space   停机(目标归零)
  v       切换 扭矩 <-> 速度 模式
  d       切换编码器方向(并重新校准)
  0~6     快速设电压档位(0/0.3/0.6/0.9/1.2/1.5/1.8 V)
  c       清空曲线历史
  q/Esc   退出

用法:
  python foc_dash.py              # 默认 COM5
  python foc_dash.py COM7         # 指定端口
  python foc_dash.py COM7 115200  # 指定端口和波特率
"""
import re
import sys
import time
import threading
from collections import deque

import serial
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.gridspec import GridSpec

# ============ 串口协议解析 ============
# 板子输出格式(来自 milestone 文档的代码):
#   "模式: 0, 目标: 0.00, 角度: -9.7577, 速度: -0.115, 电压: 0.000"
#   "设置目标电压为: 0.30 V"          ← 命令回显
#   "已切换到速度模式,..."            ← 模式切换回显
# 模式号:0=torque(扭矩),1=velocity(速度),2=angle(角度)

MODE_NAMES = {0: "扭矩TORQUE", 1: "速度VELOCITY", 2: "角度ANGLE"}

# 用正则一次匹配 5 个字段,最稳
_TEL_RE = re.compile(
    r"模式\s*[:：]\s*(\d+).*?"
    r"目标\s*[:：]\s*(-?[\d.]+).*?"
    r"角度\s*[:：]\s*(-?[\d.]+).*?"
    r"速度\s*[:：]\s*(-?[\d.]+).*?"
    r"电压\s*[:：]\s*(-?[\d.]+)"
)


def parse_telemetry(line: str):
    """解析一行遥测数据,返回 dict 或 None(非遥测行)"""
    m = _TEL_RE.search(line)
    if not m:
        return None
    try:
        return {
            "mode": int(m.group(1)),
            "target": float(m.group(2)),
            "angle": float(m.group(3)),
            "velocity": float(m.group(4)),
            "voltage": float(m.group(5)),
        }
    except (ValueError, IndexError):
        return None


# ============ 全局共享状态 ============
class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.last_telemetry = None      # 最近一帧解析数据
        self.messages = deque(maxlen=6) # 板子回显的文本(命令响应)
        self.t0 = time.time()
        # 滚动曲线(保留最近 30 秒,约 1500 点 @ 50Hz)
        MAX = 1500
        self.t_buf = deque(maxlen=MAX)
        self.angle_buf = deque(maxlen=MAX)
        self.vel_buf = deque(maxlen=MAX)
        self.tgt_buf = deque(maxlen=MAX)
        self.volt_buf = deque(maxlen=MAX)
        self.cmd_count = 0
        self.pkt_count = 0

    def push_telemetry(self, data):
        with self.lock:
            self.last_telemetry = data
            self.pkt_count += 1
            t = time.time() - self.t0
            self.t_buf.append(t)
            self.angle_buf.append(data["angle"])
            self.vel_buf.append(data["velocity"])
            self.tgt_buf.append(data["target"])
            self.volt_buf.append(data["voltage"])

    def push_message(self, msg):
        with self.lock:
            self.messages.append(msg)


# ============ 串口读取线程 ============
def serial_worker(port, baud, state: State, stop_evt: threading.Event):
    try:
        ser = serial.Serial(port, baud, timeout=0.2)
    except Exception as e:
        state.push_message(f"[串口错误] {e}")
        return
    state.push_message(f"[已连接 {port} @ {baud}]")
    while not stop_evt.is_set():
        try:
            raw = ser.readline()
        except Exception:
            continue
        if not raw:
            continue
        try:
            line = raw.decode("utf-8", errors="replace").rstrip()
        except Exception:
            continue
        if not line:
            continue
        # 先尝试解析遥测
        data = parse_telemetry(line)
        if data:
            state.push_telemetry(data)
        else:
            # 非遥测 = 命令回显或提示,存起来显示
            state.push_message(line)
    try:
        ser.close()
    except Exception:
        pass
    state.push_message("[串口已断开]")


# ============ 命令发送 ============
class Commander:
    def __init__(self, port, baud):
        self._lock = threading.Lock()
        try:
            self.ser = serial.Serial(port, baud, write_timeout=1)
            self.ok = True
        except Exception:
            self.ser = None
            self.ok = False

    def send(self, cmd: str):
        if not self.ok:
            return False
        with self._lock:
            try:
                self.ser.write((cmd + "\n").encode())
                self.ser.flush()
                return True
            except Exception:
                return False

    def set_torque(self, volts: float):
        return self.send(f"m{volts:.2f}")

    def set_velocity(self, v: float):
        return self.send(f"T{v:.2f}")

    def stop(self):
        # 两个模式都先归零最稳
        self.send("m0")
        self.send("T0")

    def toggle_mode(self):
        self.send("v")

    def toggle_dir(self):
        self.send("d")

    def close(self):
        if self.ser:
            try: self.ser.close()
            except Exception: pass


# ============ 可视化主程序 ============
def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM5"
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200

    state = State()
    stop_evt = threading.Event()

    # 启动串口读取线程
    reader = threading.Thread(target=serial_worker, args=(port, baud, state, stop_evt), daemon=True)
    reader.start()

    # 命令发送器(单独开一个串口实例,避免和读取线程抢)
    cmd = Commander(port, baud)
    if not cmd.ok:
        print(f"⚠ 无法打开 {port} 发命令,只读模式")

    # 命令发送器(单独开一个串口实例,避免和读取线程抢)
    cmd = Commander(port, baud)
    if not cmd.ok:
        print(f"⚠ 无法打开 {port} 发命令,只读模式")

    # 当前目标值跟踪(用于 ↑↓ 调节)
    cur_target = {"val": 0.0}

    # ---- matplotlib 界面 ----
    # 中文字体设置(必须在创建 figure 之前设)
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False  # 负号用 ASCII 减号,避免字体缺字乱码
    plt.rcParams["font.family"] = "sans-serif"

    fig = plt.figure(figsize=(13, 7))
    fig.canvas.manager.set_window_title("FOC 实时调试 — COM5")
    gs = GridSpec(2, 2, width_ratios=[2, 1], hspace=0.45, wspace=0.25,
                  left=0.07, right=0.97, top=0.92, bottom=0.08)

    ax_angle = fig.add_subplot(gs[0, 0])
    ax_vel = fig.add_subplot(gs[1, 0])
    ax_info = fig.add_subplot(gs[:, 1])
    ax_info.axis("off")

    # 角度曲线
    line_angle, = ax_angle.plot([], [], "b-", lw=1.2, label="角度 (rad)")
    ax_angle.set_title("转子角度 (AS5600)", fontsize=11)
    ax_angle.set_ylabel("rad")
    ax_angle.grid(True, alpha=0.3)
    ax_angle.legend(loc="upper left", fontsize=9)

    # 速度曲线(双线:实际 + 目标)
    line_vel, = ax_vel.plot([], [], "g-", lw=1.2, label="实际速度 (rad/s)")
    line_tgt, = ax_vel.plot([], [], "r--", lw=1, alpha=0.7, label="目标")
    ax_vel.set_title("转速", fontsize=11)
    ax_vel.set_ylabel("rad/s")
    ax_vel.set_xlabel("时间 (s)")
    ax_vel.grid(True, alpha=0.3)
    ax_vel.legend(loc="upper left", fontsize=9)

    # 右侧信息面板
    # 注意:不能用 family="monospace"!它会强制用 DejaVu Sans Mono(无中文),导致方块乱码。
    # 用 Consolas(数字半等宽)+ Microsoft YaHei(中文回退)的组合
    panel_font = ["Consolas", "Microsoft YaHei", "SimHei", "DejaVu Sans Mono"]
    info_text = ax_info.text(0.02, 0.98, "", va="top", ha="left",
                             family=panel_font, fontsize=10,
                             transform=ax_info.transAxes)
    msg_text = ax_info.text(0.02, 0.30, "", va="top", ha="left",
                            family=panel_font, fontsize=9, color="#555",
                            transform=ax_info.transAxes)

    # ---- 键盘控制 ----
    help_lines = [
        "按键控制:",
        " ↑/↓  调目标(±0.1V 或 ±1 rad/s)",
        " SPC  停机(归零)",
        "  v   切换 扭矩<->速度 模式",
        "  d   切换编码器方向",
        " 0-6  电压档位(0/0.3/.../1.8V)",
        "  c   清空曲线",
        " q/ESC 退出",
    ]

    def on_key(event):
        if event.key is None:
            return
        k = event.key.lower() if isinstance(event.key, str) else ""
        tel = state.last_telemetry
        mode = tel["mode"] if tel else 0
        # 同步当前目标到板子实际值
        if tel:
            cur_target["val"] = tel["target"]

        if k in ("q", "escape"):
            cmd.stop()
            plt.close(fig)
        elif k == " ":
            cur_target["val"] = 0.0
            cmd.stop()
            state.push_message("[← 停机]")
        elif k == "up":
            step = 1.0 if mode == 1 else 0.1
            cur_target["val"] += step
            cmd.set_torque(cur_target["val"]) if mode == 0 else cmd.set_velocity(cur_target["val"])
            state.push_message(f"[↑ 目标→{cur_target['val']:.2f}]")
        elif k == "down":
            step = 1.0 if mode == 1 else 0.1
            cur_target["val"] -= step
            cmd.set_torque(cur_target["val"]) if mode == 0 else cmd.set_velocity(cur_target["val"])
            state.push_message(f"[↓ 目标→{cur_target['val']:.2f}]")
        elif k == "v":
            cmd.toggle_mode()
            state.push_message("[← 切换模式]")
        elif k == "d":
            cmd.toggle_dir()
            state.push_message("[← 切换方向]")
        elif k == "c":
            with state.lock:
                state.t_buf.clear()
                state.angle_buf.clear()
                state.vel_buf.clear()
                state.tgt_buf.clear()
                state.volt_buf.clear()
            state.push_message("[← 清空曲线]")
        elif k in "0123456":
            v = int(k) * 0.3
            cur_target["val"] = v
            cmd.set_torque(v)
            state.push_message(f"[← 电压档 {v:.1f}V]")

    fig.canvas.mpl_connect("key_press_event", on_key)

    # ---- 动画刷新 ----
    def update(frame):
        with state.lock:
            t = list(state.t_buf)
            ang = list(state.angle_buf)
            vel = list(state.vel_buf)
            tgt = list(state.tgt_buf)
            tel = state.last_telemetry
            msgs = list(state.messages)

        if t:
            line_angle.set_data(t, ang)
            line_vel.set_data(t, vel)
            line_tgt.set_data(t, tgt)
            # 自适应横轴(滚动窗口)
            tmax = t[-1]
            tmin = max(0, tmax - 20)  # 显示最近 20 秒
            for ax in (ax_angle, ax_vel):
                ax.set_xlim(tmin, tmax if tmax > tmin else tmin + 1)
            # 角度纵轴:数据范围 ±10%
            amin, amax = min(ang), max(ang)
            pad = max(0.5, (amax - amin) * 0.15)
            ax_angle.set_ylim(amin - pad, amax + pad)
            # 速度纵轴:对称,以最大绝对值为准
            vmax = max(abs(max(vel + tgt)), abs(min(vel + tgt)), 1)
            ax_vel.set_ylim(-vmax * 1.2, vmax * 1.2)

        # 右侧信息面板
        if tel:
            mode_str = MODE_NAMES.get(int(tel["mode"]), "?")
            info = [
                "═══ 实时状态 ═══",
                f"模式      : {mode_str}",
                f"目标值    : {tel['target']:+7.2f}",
                f"角度      : {tel['angle']:+7.2f} rad  ({tel['angle']*57.2958:+6.1f}°)",
                f"速度      : {tel['velocity']:+7.2f} rad/s",
                f"电压(q)   : {tel['voltage']:+7.2f} V",
                "",
                f"数据包     : {state.pkt_count}",
                f"命令数     : {state.cmd_count}",
                "",
                "────── 控制帮助 ──────",
            ]
            info_text.set_text("\n".join(info + help_lines))
        else:
            info_text.set_text("\n".join(["(等待数据...)", ""] + help_lines))

        # 消息栏(板子回显)
        if msgs:
            # 最近的消息在最后,显示时倒序(新的在上)
            recent = list(reversed(msgs))[:6]
            msg_text.set_text("── 板子回显(最新在上)──\n" + "\n".join(recent))

        return line_angle, line_vel, line_tgt, info_text, msg_text

    ani = animation.FuncAnimation(fig, update, interval=100, blit=False, cache_frame_data=False)

    def on_close(event):
        cmd.stop()
        stop_evt.set()
        cmd.close()
    fig.canvas.mpl_connect("close_event", on_close)

    print(f"\nFOC 调试控制台已启动 → {port} @ {baud}")
    print("窗口获得焦点后按键控制。按 q 或关闭窗口退出。\n")
    try:
        plt.show()
    finally:
        cmd.stop()
        stop_evt.set()
        cmd.close()


if __name__ == "__main__":
    main()
