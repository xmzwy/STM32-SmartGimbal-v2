"""
radar_viewer.py v3 — STM32 SmartGimbal 雷达上位机
修复: COM口手动选择、异常保护防卡死、自动清理旧数据、扫描间自动复位
"""

import serial
import serial.tools.list_ports
import threading
import math
import time
import queue
import tkinter as tk
from tkinter import ttk, messagebox
from collections import deque
import re

# ==================== 配置 ====================
BAUD_RATE     = 115200
MAX_RANGE     = 400
RING_STEP     = 50
SCALE         = 1.0
W, H          = 960, 640
CX, CY        = W // 2, H - 55
TRAIL_SEC     = 5.0          # 拖尾时长 (覆盖大半个扫描周期)
MAX_POINTS    = 45           # 最多画45个点
UPDATE_MS     = 50           # 20fps
SWEEP_SPEED   = 400          # 扫描线动画速度: 度/秒 (瞬时跟随)
QUEUE_SIZE    = 500
STALE_SEC     = 30           # 超过30秒未更新的点才清理

# 颜色
BG_CLR       = '#080a10'
GRID_CLR     = '#1a3020'
GRID_MAJ_CLR = '#206030'
SWEEP_CLR    = '#00ee40'
DANGER_CLR   = '#ff3030'
WARNING_CLR  = '#ffcc20'
SAFE_CLR     = '#20ee40'
TRACKING_CLR = '#00ccff'
TEXT_CLR     = '#a0cca0'
BTN_BG       = '#1a2a1a'
BTN_FG       = '#80cc80'

# ==================== 坐标转换 ====================
def polar_xy(angle_deg, dist_cm):
    """0deg=左, 90deg=上(前), 180deg=右"""
    rad = math.radians(180 - angle_deg)
    return CX + dist_cm * SCALE * math.cos(rad), CY - dist_cm * SCALE * math.sin(rad)

# ==================== 串口线程 ====================
class SerialReader(threading.Thread):
    def __init__(self, port, queue_out):
        super().__init__(daemon=True)
        self.port = port
        self.queue = queue_out
        self.running = True
        self.ser = None
        self.status = "未连接"

    def run(self):
        try:
            self.ser = serial.Serial(self.port, BAUD_RATE, timeout=0.5)
            self.ser.reset_input_buffer()
            self.status = f"{self.port} 已连接"
        except Exception as e:
            self.status = f"连接失败: {e}"
            return

        buf = ""
        while self.running:
            try:
                if not self.ser or not self.ser.is_open:
                    break
                n = self.ser.in_waiting or 1
                raw = self.ser.read(n)
                if not raw:
                    continue
                buf += raw.decode('utf-8', errors='ignore')

                while '\n' in buf:
                    line, buf = buf.split('\n', 1)
                    self._parse(line.strip())
            except serial.SerialException:
                self.status = "串口断开"
                break
            except Exception:
                pass  # 单行解析失败不影响整体

        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.status = "已断开"

    def _parse(self, line):
        if not line:
            return

        # 检测扫描起止标记
        if '[SCAN START]' in line:
            self.queue.put(('scan_start', None))
            return
        if '[SCAN DONE]' in line:
            m = re.search(r'Safe:\s*(\d+)', line)
            safe_angle = int(m.group(1)) if m else None
            self.queue.put(('scan_done', safe_angle))
            return

        # 匹配两种格式:
        #   "ANGLE: 90 DIST: 24.2 cm [DANGER]"   (标准格式, 可能带 "RAW: " 前缀)
        #   "A=165deg D=   33.9cm [DANGER]"       (紧凑格式)
        m = re.search(r'ANGLE:\s*(\d+)\s+DIST:\s*([\d.-]+)\s*cm\s*\[(\w+)\]', line)
        if not m:
            m = re.search(r'A=\s*(\d+)deg\s+D=\s*([\d.-]+)cm\s*\[(\w+)\]', line)
        if not m:
            return
        if m:
            self.queue.put(('data', {
                'angle': int(m.group(1)),
                'distance': float(m.group(2)),
                'status': m.group(3),
            }))

    def stop(self):
        self.running = False
        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
        except Exception:
            pass

# ==================== GUI ====================
class RadarApp:
    def __init__(self, root):
        self.root = root
        self.root.title("STM32 SmartGimbal Radar v3")
        self.root.geometry(f"{W}x{H}")
        self.root.resizable(False, False)
        self.root.configure(bg=BG_CLR)

        # 数据
        self.points = {}          # angle -> {distance, status, timestamp}
        self.trail = deque(maxlen=120)
        self.target_angle = 90    # 数据目标角度
        self.display_angle = 90.0 # 动画显示角度 (浮点, 平滑插值)
        self.safe_angle = None
        self.safe_dist = None
        self.scan_active = False
        self.point_count = 0
        self._last_frame = time.time()

        # 串口
        self.serial_thread = None
        self.data_queue = queue.Queue(maxsize=QUEUE_SIZE)

        # 布局
        self._build_ui()

        # 延迟刷新串口列表 (等 tk 主循环就绪)
        self.root.after(300, self._refresh_ports)

        # 启动刷新循环
        self._update()

    def _build_ui(self):
        # 顶部控制栏
        ctrl_frame = tk.Frame(self.root, bg=BG_CLR, height=36)
        ctrl_frame.pack(fill=tk.X, side=tk.TOP)
        ctrl_frame.pack_propagate(False)

        # COM口选择
        tk.Label(ctrl_frame, text="COM:", bg=BG_CLR, fg=TEXT_CLR,
                 font=('Consolas', 10)).pack(side=tk.LEFT, padx=(8, 2))

        self.combo_var = tk.StringVar()
        self.combo = ttk.Combobox(ctrl_frame, textvariable=self.combo_var,
                                  width=14, state='readonly',
                                  font=('Consolas', 10))
        self.combo.pack(side=tk.LEFT, padx=2)
        self.combo['values'] = ["检测中, 请稍候..."]

        # 刷新按钮
        tk.Button(ctrl_frame, text="↻", command=self._refresh_ports,
                  bg=BTN_BG, fg=BTN_FG, font=('Consolas', 10), width=3,
                  relief=tk.FLAT).pack(side=tk.LEFT, padx=2)

        # 连接/断开按钮
        self.btn_conn = tk.Button(ctrl_frame, text="连接", command=self._toggle_connect,
                                  bg='#204020', fg='#80ff80',
                                  font=('Microsoft YaHei', 10), width=7,
                                  relief=tk.FLAT)
        self.btn_conn.pack(side=tk.LEFT, padx=4)

        # 状态
        self.lbl_status = tk.Label(ctrl_frame, text="请选择COM口并连接",
                                   bg=BG_CLR, fg=TEXT_CLR,
                                   font=('Microsoft YaHei', 9))
        self.lbl_status.pack(side=tk.LEFT, padx=10)

        # 清除按钮
        tk.Button(ctrl_frame, text="清除画面", command=self._clear_canvas,
                  bg=BTN_BG, fg=BTN_FG, font=('Microsoft YaHei', 9), width=8,
                  relief=tk.FLAT).pack(side=tk.RIGHT, padx=8)

        # 画布
        self.cv = tk.Canvas(self.root, width=W, height=H-36,
                            bg=BG_CLR, highlightthickness=0)
        self.cv.pack(fill=tk.BOTH, expand=True)

        # 画网格
        self._draw_grid()

        # 预创建动态图形对象
        self._sweep_id = self.cv.create_line(0, 0, 0, 0, fill=SWEEP_CLR, width=2)
        self._blip_pool = []
        for _ in range(MAX_POINTS):
            oid = self.cv.create_oval(0, 0, 0, 0, fill='', outline='', state='hidden')
            self._blip_pool.append(oid)

        # 安全角十字线
        self._cross_id = self.cv.create_line(0, 0, 0, 0,
                                             fill=TRACKING_CLR, width=2,
                                             state='hidden')
        self._ring_id = self.cv.create_oval(0, 0, 0, 0,
                                            outline=TRACKING_CLR, width=2,
                                            state='hidden')
        self._safe_text_id = self.cv.create_text(
            CX, 30, text="", anchor='n', fill=TRACKING_CLR,
            font=('Microsoft YaHei', 13, 'bold'), state='hidden')

        # 信息文本
        self._info_id = self.cv.create_text(
            10, 8, text="", anchor='nw', fill=TEXT_CLR,
            font=('Consolas', 9))

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    def _draw_grid(self):
        c = self.cv
        # 距离圈
        for r in range(RING_STEP, MAX_RANGE + 1, RING_STEP):
            pts = []
            for a in range(0, 181, 2):
                x, y = polar_xy(a, r)
                pts.extend([x, y])
            clr = GRID_MAJ_CLR if r % 100 == 0 else GRID_CLR
            c.create_line(*pts, fill=clr, width=1, tags='grid')
        # 距离标签
        for r in range(50, MAX_RANGE + 1, 50):
            x, y = polar_xy(90, r)
            c.create_text(x, y - 10, text=str(r),
                          fill=GRID_MAJ_CLR, font=('Consolas', 7), tags='grid')
        # 角度线
        for a in range(0, 181, 30):
            ex, ey = polar_xy(a, MAX_RANGE)
            c.create_line(CX, CY, ex, ey, fill=GRID_CLR, width=1, tags='grid')
        # 角度标签
        for a in range(0, 181, 30):
            ex, ey = polar_xy(a, MAX_RANGE + 18)
            c.create_text(ex, ey, text=f"{a}°",
                          fill=TEXT_CLR, font=('Consolas', 8), tags='grid')
        # 标题
        c.create_text(CX, H - 48, text="0 — 400 cm | STM32 SmartGimbal",
                      fill=TEXT_CLR, font=('Microsoft YaHei', 8), tags='grid')

    def _refresh_ports(self):
        try:
            ports = []
            for p in serial.tools.list_ports.comports():
                label = f"{p.device}  {p.description[:35]}"
                ports.append(label)
            if ports:
                self.combo['values'] = ports
                # 自动选 STM32 常用串口
                for i, p in enumerate(ports):
                    lower = p.lower()
                    if any(kw in lower for kw in
                           ('stlink','st-link','stm32','ch340','ch341','cp210','com3')):
                        self.combo.current(i)
                        return
                self.combo.current(0)
            else:
                self.combo['values'] = ["(未检测到串口 — 请检查USB连接后点刷新)"]
                self.combo.current(0)
        except Exception as e:
            self.combo['values'] = [f"(检测失败: {e})"]

    def _toggle_connect(self):
        if self.serial_thread and self.serial_thread.is_alive():
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        sel = self.combo_var.get()
        if not sel or sel.startswith('('):
            messagebox.showwarning("提示", "请先选择串口")
            return
        port = sel.split()[0]  # 取空格分隔的第一段 = COMx
        self.serial_thread = SerialReader(port, self.data_queue)
        self.serial_thread.start()
        self.btn_conn.config(text="断开", bg='#402020', fg='#ff8080')
        self.lbl_status.config(text=f"连接中...")
        # 1秒后检查状态
        self.root.after(1000, self._check_connect)

    def _check_connect(self):
        if self.serial_thread and self.serial_thread.is_alive():
            self.lbl_status.config(
                text=self.serial_thread.status, fg=SWEEP_CLR)
        elif self.serial_thread:
            self.lbl_status.config(
                text=self.serial_thread.status, fg=DANGER_CLR)

    def _disconnect(self):
        if self.serial_thread:
            self.serial_thread.stop()
        self.btn_conn.config(text="连接", bg='#204020', fg='#80ff80')
        self.lbl_status.config(text="已断开", fg=TEXT_CLR)

    def _clear_canvas(self):
        self.points.clear()
        self.trail.clear()
        self.safe_angle = None
        self.safe_dist = None
        self.scan_active = False
        self.point_count = 0

    # ==================== 主循环 ====================
    def _update(self):
        try:
            self._process_queue()
            self._redraw()
        except Exception:
            pass  # 任何异常都不中断刷新循环

        self.root.after(UPDATE_MS, self._update)

    def _process_queue(self):
        now = time.time()
        count = 0
        while count < 40:  # 每帧最多处理40条 (匹配低帧率)
            try:
                item = self.data_queue.get_nowait()
            except queue.Empty:
                break

            msg_type, payload = item
            if msg_type == 'scan_start':
                # 新扫描开始: 清除上一轮数据
                self.points.clear()
                self.trail.clear()
                self.scan_active = True
                self.safe_angle = None
                self.safe_dist = None
                self.point_count = 0
                continue

            if msg_type == 'scan_done':
                self.scan_active = False
                if payload is not None:
                    self.safe_angle = payload
                    # 从points中查找该角度的距离
                    if payload in self.points:
                        self.safe_dist = self.points[payload]['distance']
                continue

            if msg_type == 'data':
                d = payload
                angle = d['angle']
                dist = d['distance']
                status = d['status']

                # ★ 无论距离是否有效, 都更新目标角度 (扫描线跟着舵机走)
                self.target_angle = angle

                # 无效距离不加入显示, 但角度已更新
                if dist < 0:
                    continue

                entry = {'angle': angle, 'distance': dist,
                         'status': status, 'timestamp': now}

                self.points[angle] = entry
                self.trail.append(entry)
                self.point_count += 1

            count += 1

        # 清理超老旧点 (STALE_SEC秒未更新)
        stale = [a for a, p in self.points.items()
                 if now - p['timestamp'] > STALE_SEC]
        for a in stale:
            del self.points[a]

    def _redraw(self):
        c = self.cv
        now = time.time()
        dt = now - self._last_frame
        self._last_frame = now

        # === 扫描线平滑动画 (指数衰减追随) ===
        # 数据点间小步平滑, 模式切换/安全角跳转时快速响应
        target = self.target_angle
        cur = self.display_angle
        diff = target - cur
        # 每帧追赶剩余距离的 35%, 20fps下约0.5秒接近目标
        cur += diff * 0.35
        if abs(diff) < 0.3:
            cur = float(target)
        self.display_angle = cur

        # 画扫描线
        sx, sy = polar_xy(cur, MAX_RANGE + 8)
        c.coords(self._sweep_id, CX, CY, sx, sy)
        c.itemconfigure(self._sweep_id,
                        fill=SWEEP_CLR if self.scan_active else '#005010')

        # === 收集blip: 最新点 + 拖尾 (不限角度, 允许同角度多点) ===
        # 1. 每个角度的最新读数 (锚点, 不按年龄过滤)
        draw = list(self.points.values())

        # 2. 从轨迹取最近的点做拖尾 (5秒内), 去重避免同角度同位置
        seen_keys = {(p['angle'], round(p['distance'])) for p in draw}
        for pt in self.trail:
            age = now - pt['timestamp']
            if age > TRAIL_SEC:
                continue
            key = (pt['angle'], round(pt['distance']))
            if key in seen_keys:
                continue
            seen_keys.add(key)
            draw.append(pt)
            if len(draw) >= MAX_POINTS:
                break

        # 按时间排序: 新的在前, 旧的在后
        draw.sort(key=lambda p: p['timestamp'], reverse=True)
        draw = draw[:MAX_POINTS]

        # === 绘制 ===
        if not hasattr(self, '_blip_state'):
            self._blip_state = [None] * len(self._blip_pool)

        for i, pt in enumerate(draw):
            if i >= len(self._blip_pool):
                break

            dist = pt['distance']
            age = now - pt['timestamp']
            px, py = polar_xy(pt['angle'], dist)

            # 时间越新点越大: 0~0.5s=大点, 0.5~2s=中点, >2s=小点
            if age < 0.5:
                r = 4.5
            elif age < 2.0:
                r = 3.0
            else:
                r = 2.0

            key = (int(px), int(py), r)
            if self._blip_state[i] == key:
                continue
            self._blip_state[i] = key

            # 越老越暗
            alpha = max(0.12, 1.0 - age / TRAIL_SEC)
            if dist <= 50:
                clr = self._hex_fade(DANGER_CLR, alpha)
            elif dist <= 100:
                clr = self._hex_fade(WARNING_CLR, alpha)
            else:
                clr = self._hex_fade(SAFE_CLR, alpha)

            oid = self._blip_pool[i]
            c.coords(oid, px - r, py - r, px + r, py + r)
            c.itemconfigure(oid, fill=clr, outline='', state='normal')

        # 隐藏多余
        for i in range(len(draw), len(self._blip_pool)):
            if self._blip_state[i] is not None:
                self._blip_state[i] = None
                c.itemconfigure(self._blip_pool[i], state='hidden')

        # === 安全角 ===
        if self.safe_angle is not None:
            tx, ty = polar_xy(self.safe_angle,
                              min(self.safe_dist or MAX_RANGE, MAX_RANGE))
            c.coords(self._cross_id, tx - 8, ty, tx + 8, ty)
            c.itemconfigure(self._cross_id, state='normal')
            c.coords(self._ring_id, tx - 10, ty - 10, tx + 10, ty + 10)
            c.itemconfigure(self._ring_id, state='normal')
            c.itemconfigure(self._safe_text_id,
                            text=f"> SAFE: {self.safe_angle}deg"
                                 f" {self.safe_dist:.0f}cm" if self.safe_dist
                                 else f"> SAFE: {self.safe_angle}deg",
                            state='normal')
        else:
            c.itemconfigure(self._cross_id, state='hidden')
            c.itemconfigure(self._ring_id, state='hidden')
            c.itemconfigure(self._safe_text_id, state='hidden')

        # === 状态 ===
        conn = self.serial_thread.status if (
            self.serial_thread and self.serial_thread.is_alive()
        ) else "disconnected"
        c.itemconfigure(self._info_id,
                        text=f"Pts:{len(self.points)} | "
                             f"{'SCAN' if self.scan_active else 'idle'} | "
                             f"{conn}")

    def _hex_fade(self, hex_color, alpha):
        r = int(hex_color[1:3], 16)
        g = int(hex_color[3:5], 16)
        b = int(hex_color[5:7], 16)
        f = max(0.06, alpha)
        return f'#{int(r*f):02x}{int(g*f):02x}{int(b*f):02x}'

    def on_close(self):
        if self.serial_thread:
            self.serial_thread.stop()
        self.root.destroy()

# ==================== 入口 ====================
def main():
    import sys, io
    if sys.platform == 'win32':
        sys.stdout = io.TextIOWrapper(
            sys.stdout.buffer, encoding='utf-8', errors='replace')

    root = tk.Tk()
    RadarApp(root)
    tk.mainloop()

if __name__ == '__main__':
    main()
