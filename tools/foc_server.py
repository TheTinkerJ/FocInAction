"""
foc_server.py — FOC 调试网页后端

启动后,浏览器打开 http://localhost:8000 就能看到控制台。

架构:
    STM32 (CH340 串口)  ←→  本程序  ←→  浏览器
       ↑                            ↑
   串口读遥测/写命令          WebSocket 双向推送

页面交互:
    - 浏览器连上 → 收到串口的实时遥测,画曲线 + 显示
    - 浏览器点按钮 → 发命令字符串 → 本程序写到串口

用法:
    python foc_server.py              # 默认 COM5 @ 115200
    python foc_server.py COM7         # 指定端口
    python foc_server.py COM7 9600    # 指定端口和波特率
"""
import asyncio
import json
import threading
import time
from pathlib import Path

import serial
import serial.tools.list_ports
import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse

# ============ 配置 ============
DEFAULT_PORT = "COM5"
DEFAULT_BAUD = 115200
HERE = Path(__file__).parent

# ============ 串口管理(独立线程读,异步发命令)============
class SerialBridge:
    """串口读写桥:一个后台线程持续读,主线程可发命令"""

    def __init__(self, port, baud):
        self.port_name = port
        self.baud = baud
        self.ser = None
        self._write_lock = threading.Lock()
        self.connected = False
        self.last_error = ""
        # 给所有 WebSocket 客户端广播的数据
        self.clients = set()
        self.clients_lock = threading.Lock()
        # 最近一次解析出的遥测(给新连上的客户端立即同步)
        self.last_telemetry = None
        # 最近一次电流采样(INA240 #CUR 行)
        self.last_current = None
        # 最近 N 条原始串口消息(给新客户端看历史)
        self.recent_raw = []
        self.loop = None  # 主事件循环(用于跨线程广播)

    def open(self):
        try:
            self.ser = serial.Serial(self.port_name, self.baud, timeout=0.2)
            self.connected = True
            self.last_error = ""
            return True
        except Exception as e:
            self.connected = False
            self.last_error = str(e)
            return False

    def write(self, data: bytes):
        """线程安全地写串口(发命令给 STM32)"""
        if not self.connected or self.ser is None:
            return False
        with self._write_lock:
            try:
                self.ser.write(data)
                self.ser.flush()
                return True
            except Exception:
                return False

    def reader_loop(self):
        """后台线程:持续读串口,解析遥测,广播给 WebSocket 客户端"""
        buf = b""
        while self.connected and self.ser is not None:
            try:
                chunk = self.ser.read(self.ser.in_waiting or 1)
                if not chunk:
                    continue
                buf += chunk
                # 按换行符拆行
                while b"\n" in buf:
                    line_bytes, buf = buf.split(b"\n", 1)
                    line = line_bytes.decode("utf-8", errors="replace").rstrip()
                    if not line:
                        continue
                    self._handle_line(line)
            except Exception as e:
                self.last_error = str(e)
                self.connected = False
                break

    def _handle_line(self, line: str):
        """处理一行串口数据:解析遥测/电流/原始消息"""
        # 优先识别 #CUR 行(电流采样,跟 PLOTTER 不同步)
        cur = parse_current(line)
        if cur:
            self.last_current = cur
            msg = {"type": "current", "data": cur, "ts": time.time()}
            # 不存 recent_raw(电流独立流,避免刷屏)
        else:
            tel = parse_telemetry(line)
            msg = {"type": "raw", "text": line, "ts": time.time()}
            if tel:
                tel["ts"] = time.time()
                self.last_telemetry = tel
                msg = {"type": "telemetry", "data": tel, "ts": time.time()}
            # 留最近 50 条原始消息
            self.recent_raw.append(line)
            if len(self.recent_raw) > 50:
                self.recent_raw.pop(0)
        # 广播到所有 WebSocket 客户端(跨线程,用 call_soon)
        if self.loop:
            asyncio.run_coroutine_threadsafe(self._broadcast(msg), self.loop)

    async def _broadcast(self, msg: dict):
        """广播消息给所有在线 WebSocket 客户端"""
        dead = []
        with self.clients_lock:
            for ws in self.clients:
                try:
                    await ws.send_json(msg)
                except Exception:
                    dead.append(ws)
            for ws in dead:
                self.clients.discard(ws)


# ============ 遥测解析 ============
# 新固件 Plotter 格式:"T,0.300,1.234,9.5,0.850"
# 旧固件人读格式:  "模式:0, 目标:0.30, 角度:1.23, 速度:9.5, 电压:0.85"
import re
_PLOTTER_RE = re.compile(r"^([TVA]),(-?[\d.]+),(-?[\d.]+),(-?[\d.]+),(-?[\d.]+)")
_HUMAN_RE = re.compile(
    r"模式\s*[:：]\s*(\d+).*?目标\s*[:：]\s*(-?[\d.]+).*?角度\s*[:：]\s*(-?[\d.]+)"
    r".*?速度\s*[:：]\s*(-?[\d.]+).*?电压\s*[:：]\s*(-?[\d.]+)"
)
_MODE_MAP = {"T": "torque", "V": "velocity", "A": "angle", "0": "torque",
             "1": "velocity", "2": "angle"}


def parse_telemetry(line: str):
    """解析遥测,返回 dict 或 None"""
    m = _PLOTTER_RE.match(line)
    if m:
        return {
            "mode": _MODE_MAP.get(m.group(1), "?"),
            "mode_char": m.group(1),
            "target": float(m.group(2)),
            "angle": float(m.group(3)),
            "velocity": float(m.group(4)),
            "voltage": float(m.group(5)),
        }
    m = _HUMAN_RE.search(line)
    if m:
        return {
            "mode": _MODE_MAP.get(m.group(1), "?"),
            "mode_char": m.group(1),
            "target": float(m.group(2)),
            "angle": float(m.group(3)),
            "velocity": float(m.group(4)),
            "voltage": float(m.group(5)),
        }
    return None


# 电流采样格式:"#CUR,0.123,-0.045"(U 相, W 相,单位 A)
_CUR_RE = re.compile(r"^#CUR,(-?[\d.]+),(-?[\d.]+)")


def parse_current(line: str):
    """解析 #CUR 行,返回 {"u": float, "w": float} 或 None"""
    m = _CUR_RE.match(line)
    if m:
        return {"u": float(m.group(1)), "w": float(m.group(2))}
    return None


# ============ FastAPI 应用 ============
app = FastAPI()
bridge: SerialBridge = None  # 启动时赋值


@app.get("/")
async def index():
    """返回网页(读同目录 index.html)"""
    html_path = HERE / "index.html"
    return HTMLResponse(html_path.read_text(encoding="utf-8"))


@app.get("/api/status")
async def status():
    return {
        "connected": bridge.connected,
        "port": bridge.port_name,
        "baud": bridge.baud,
        "last_error": bridge.last_error,
    }


@app.get("/api/ports")
async def list_ports():
    """列出当前可用的串口(给前端切换端口用)"""
    return [{"device": p.device, "description": p.description}
            for p in serial.tools.list_ports.comports()]


@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket):
    await ws.accept()
    # 注册客户端
    with bridge.clients_lock:
        bridge.clients.add(ws)
    # 发送最近的历史
    try:
        await ws.send_json({"type": "history", "lines": bridge.recent_raw[-20:]})
        if bridge.last_telemetry:
            await ws.send_json({"type": "telemetry", "data": bridge.last_telemetry})
        if bridge.last_current:
            await ws.send_json({"type": "current", "data": bridge.last_current})
        # 发命令循环
        while True:
            msg = await ws.receive_text()
            # 浏览器发来的命令,转成 bytes 写串口(自动加换行)
            try:
                obj = json.loads(msg)
                cmd = obj.get("cmd", "")
            except Exception:
                cmd = msg
            if cmd:
                ok = bridge.write((cmd + "\n").encode())
                await ws.send_json({"type": "cmd_echo", "cmd": cmd, "ok": ok})
    except WebSocketDisconnect:
        pass
    finally:
        with bridge.clients_lock:
            bridge.clients.discard(ws)


@app.on_event("startup")
async def startup():
    bridge.loop = asyncio.get_event_loop()


# ============ 入口 ============
def main():
    import sys
    port = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_PORT
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_BAUD

    global bridge
    bridge = SerialBridge(port, baud)
    print(f"打开串口 {port} @ {baud}...", end=" ")
    if bridge.open():
        print("✓")
        # 启动后台读线程
        t = threading.Thread(target=bridge.reader_loop, daemon=True)
        t.start()
        print(f"串口读取线程已启动")
    else:
        print(f"✗ ({bridge.last_error})")
        print("网页仍能打开,但收不到数据。可改端口重试。")

    print(f"\n→ 浏览器打开:http://localhost:8000")
    print(f"  Ctrl+C 退出\n")
    uvicorn.run(app, host="0.0.0.0", port=8000, log_level="warning")


if __name__ == "__main__":
    main()
