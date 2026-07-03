import tkinter as tk
from tkinter import ttk
import math
import time
import threading
import logging
from typing import Optional, Callable

import serial.tools.list_ports

from config import SystemConfig, TankId, PumpAction
from modbus_client import ModbusRTUClient
from tank_controller import TankController
from imu_reader import IMUReader
from attitude_controller import AttitudeController

logger = logging.getLogger(__name__)


class GUILogHandler(logging.Handler):
    def __init__(self, callback):
        super().__init__()
        self._callback = callback

    def emit(self, record):
        try:
            msg = self.format(record)
            level = record.levelname
            if level in ("ERROR", "CRITICAL"):
                direction = "ERR"
            elif level == "WARNING":
                direction = "WARN"
            else:
                direction = "LOG"
            if self._callback:
                self._callback(direction, msg)
        except Exception:
            pass

COLORS = {
    "bg": "#0A0E1A",
    "bg_gradient": "#0D1B2A",
    "card": "#111827",
    "card_light": "#1A2332",
    "border": "#1E3A5F",
    "border_glow": "#00D4FF",
    "accent": "#00D4FF",
    "accent_light": "#0A2A3F",
    "accent_dim": "#005577",
    "danger": "#FF3B5C",
    "success": "#00FF88",
    "warning": "#FFB800",
    "text": "#E0F0FF",
    "text_secondary": "#5A7A9A",
    "text_dim": "#3A5A7A",
    "drain": "#FF3B5C",
    "fill": "#00FF88",
    "stop": "#3A4A5A",
    "pitch_color": "#00AAFF",
    "roll_color": "#FFB800",
    "glow_cyan": "#00D4FF",
    "glow_blue": "#0066FF",
    "panel_bg": "#0F1923",
    "entry_bg": "#0D1520",
    "separator": "#1A2A3A",
}


class AttitudeIndicator(tk.Canvas):
    def __init__(self, parent, size=320, **kwargs):
        super().__init__(parent, width=size, height=size, bg=COLORS["bg"],
                         highlightthickness=0, **kwargs)
        self._size = size
        self._cx = size / 2
        self._cy = size / 2
        self._r = size / 2 - 30
        self._pitch = 0.0
        self._roll = 0.0
        self._yaw = 0.0
        self.bind("<Configure>", self._on_resize)

    def update_angles(self, pitch: float, roll: float, yaw: float = 0.0):
        self._pitch = pitch
        self._roll = roll
        self._yaw = yaw
        self.redraw()

    def _on_resize(self, event):
        self._size = min(event.width, event.height)
        self._cx = event.width / 2
        self._cy = event.height / 2
        self._r = self._size / 2 - 30
        self.redraw()

    def redraw(self):
        self.delete("all")
        cx, cy, r = self._cx, self._cy, self._r

        # 外圈发光效果
        self.create_oval(cx - r - 4, cy - r - 4, cx + r + 4, cy + r + 4,
                         fill="", outline=COLORS["border_glow"], width=1)
        self.create_oval(cx - r - 1, cy - r - 1, cx + r + 1, cy + r + 1,
                         fill="", outline=COLORS["accent_dim"], width=1)
        # 主圆
        self.create_oval(cx - r, cy - r, cx + r, cy + r,
                         fill=COLORS["card"], outline=COLORS["border"], width=2)

        roll_rad = math.radians(self._roll)
        pitch_offset = self._pitch * (r / 45.0)
        pitch_offset = max(-r * 0.8, min(r * 0.8, pitch_offset))

        dx = math.sin(roll_rad) * pitch_offset
        dy = -math.cos(roll_rad) * pitch_offset

        half_len = r * 1.5
        x1 = cx - math.cos(roll_rad) * half_len + dx
        y1 = cy - math.sin(roll_rad) * half_len + dy
        x2 = cx + math.cos(roll_rad) * half_len + dx
        y2 = cy + math.sin(roll_rad) * half_len + dy

        # 地平线发光
        self.create_line(x1, y1, x2, y2, fill=COLORS["accent_dim"], width=5)
        self.create_line(x1, y1, x2, y2, fill=COLORS["accent"], width=2)

        for angle in [-30, -20, -10, 0, 10, 20, 30]:
            offset = angle * (r / 45.0)
            offset = max(-r * 0.8, min(r * 0.8, offset))
            ly = cy + offset
            if (ly - cy) ** 2 < r ** 2:
                half_w = math.sqrt(r ** 2 - (ly - cy) ** 2) * 0.3
                lx1 = cx - half_w
                lx2 = cx + half_w
                self.create_line(lx1, ly, lx2, ly, fill=COLORS["text_dim"], width=1, dash=(3, 3))
                self.create_text(lx1 - 15, ly, text=f"{-angle}", fill=COLORS["text_secondary"],
                                 font=("微软雅黑", 7))

        # 中心十字准星
        self.create_line(cx - 15, cy, cx + 15, cy, fill=COLORS["danger"], width=2)
        self.create_line(cx, cy - 15, cx, cy + 15, fill=COLORS["danger"], width=2)
        self.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, fill=COLORS["danger"], outline="")

        # 外圈刻度点
        marker_r = r + 15
        for angle_deg in range(0, 360, 30):
            angle_rad = math.radians(angle_deg - 90)
            x = cx + math.cos(angle_rad) * marker_r
            y = cy + math.sin(angle_rad) * marker_r
            if angle_deg % 90 == 0:
                self.create_oval(x - 3, y - 3, x + 3, y + 3, fill=COLORS["accent"], outline="")
            else:
                self.create_oval(x - 1.5, y - 1.5, x + 1.5, y + 1.5, fill=COLORS["text_dim"], outline="")

        # 横滚角三角标记
        roll_marker_angle = math.radians(self._roll - 90)
        rm_x = cx + math.cos(roll_marker_angle) * (r + 8)
        rm_y = cy + math.sin(roll_marker_angle) * (r + 8)
        self.create_polygon(
            rm_x, rm_y,
            rm_x + math.cos(roll_marker_angle + 0.3) * 10,
            rm_y + math.sin(roll_marker_angle + 0.3) * 10,
            rm_x + math.cos(roll_marker_angle - 0.3) * 10,
            rm_y + math.sin(roll_marker_angle - 0.3) * 10,
            fill=COLORS["warning"], outline=""
        )

        self.create_text(cx, cy - r - 15, text=f"PITCH {self._pitch:+.1f}°",
                         fill=COLORS["pitch_color"], font=("微软雅黑", 11, "bold"))
        self.create_text(cx, cy + r + 15, text=f"ROLL {self._roll:+.1f}°",
                         fill=COLORS["roll_color"], font=("微软雅黑", 11, "bold"))
        self.create_text(cx + r + 5, cy - r + 5, text=f"ACC-Z {self._yaw:+.3f}g",
                         fill=COLORS["text_secondary"], font=("微软雅黑", 9), anchor="ne")


class TankVisualWidget(tk.Canvas):
    def __init__(self, parent, tank_name: str, size=90, **kwargs):
        super().__init__(parent, width=size, height=size + 20, bg=COLORS["bg"],
                         highlightthickness=0, **kwargs)
        self._size = size
        self._name = tank_name
        self._state = PumpAction.STOP
        self._water_level = 0.5
        self.redraw()

    def set_state(self, state: PumpAction, water_level: float = 0.5):
        self._state = state
        self._water_level = max(0, min(1, water_level))
        self.redraw()

    def redraw(self):
        self.delete("all")
        s = self._size
        pad = 8
        tank_w = s - pad * 2
        tank_h = s - pad * 2 - 10
        x1, y1 = pad, pad
        x2, y2 = pad + tank_w, pad + tank_h

        self.create_rectangle(x1, y1, x2, y2, fill=COLORS["card"],
                              outline=COLORS["border"], width=2)

        water_h = tank_h * self._water_level
        water_y = y2 - water_h
        if self._state == PumpAction.DRAIN:
            water_color = "#2A1520"
        elif self._state == PumpAction.FILL:
            water_color = "#0A2A20"
        else:
            water_color = COLORS["card_light"]

        if water_h > 0:
            self.create_rectangle(x1 + 2, water_y, x2 - 2, y2 - 2,
                                  fill=water_color, outline="")

        if self._state == PumpAction.DRAIN:
            indicator_color = COLORS["drain"]
            label = "排水"
        elif self._state == PumpAction.FILL:
            indicator_color = COLORS["fill"]
            label = "注水"
        else:
            indicator_color = COLORS["stop"]
            label = "停止"

        self.create_oval(x2 - 18, y1 + 4, x2 - 4, y1 + 18,
                         fill=indicator_color, outline="")
        self.create_text((x1 + x2) / 2, y2 + 12, text=f"{self._name}",
                         fill=COLORS["text"], font=("微软雅黑", 9, "bold"))
        self.create_text((x1 + x2) / 2, (y1 + y2) / 2, text=label,
                         fill=indicator_color, font=("微软雅黑", 9, "bold"))


class CageTopView(tk.Canvas):
    def __init__(self, parent, size=260, **kwargs):
        super().__init__(parent, width=size, height=size, bg=COLORS["bg"],
                         highlightthickness=0, **kwargs)
        self._size = size
        self._states = {tid: PumpAction.STOP for tid in TankId}
        self.redraw()

    def set_states(self, states: dict):
        self._states = states
        self.redraw()

    def _draw_tank(self, cx, cy, w, h, name, state, is_center=False):
        if state == PumpAction.DRAIN:
            color = COLORS["drain"]
            fill = "#2A1520"
        elif state == PumpAction.FILL:
            color = COLORS["fill"]
            fill = "#0A2A20"
        else:
            color = COLORS["border"]
            fill = COLORS["card"]

        if is_center:
            r = min(w, h) / 2
            self.create_oval(cx - r, cy - r, cx + r, cy + r,
                             fill=fill, outline=color, width=2)
        else:
            self.create_rectangle(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2,
                                  fill=fill, outline=color, width=2)

        self.create_text(cx, cy - 6, text=name, fill=COLORS["text"],
                         font=("微软雅黑", 9, "bold"))
        action_text = {PumpAction.STOP: "停", PumpAction.DRAIN: "排", PumpAction.FILL: "注"}
        self.create_text(cx, cy + 10, text=action_text.get(state, "停"),
                         fill=color, font=("微软雅黑", 8))

    def redraw(self):
        self.delete("all")
        s = self._size
        cx, cy = s / 2, s / 2
        gap = 8
        rect_w = 50
        rect_h = 22

        self.create_rectangle(cx - 60, cy - 60, cx + 60, cy + 60,
                              fill="", outline=COLORS["border"], width=1, dash=(4, 4))

        self._draw_tank(cx, cy, 40, 40, "中心", self._states[TankId.CENTER], is_center=True)
        self._draw_tank(cx, cy - 45 - gap, rect_w, rect_h, "北", self._states[TankId.NORTH])
        self._draw_tank(cx, cy + 45 + gap, rect_w, rect_h, "南", self._states[TankId.SOUTH])
        self._draw_tank(cx + 45 + gap, cy, rect_h, rect_w, "东", self._states[TankId.EAST])
        self._draw_tank(cx - 45 - gap, cy, rect_h, rect_w, "西", self._states[TankId.WEST])

        self.create_text(cx, 10, text="顶视图", fill=COLORS["text_secondary"],
                         font=("微软雅黑", 9))
        self.create_text(cx + 55, cy - 55, text="N", fill=COLORS["accent"],
                         font=("微软雅黑", 11, "bold"))
        self.create_text(cx + 55, cy + 55, text="S", fill=COLORS["text_secondary"],
                         font=("微软雅黑", 11))
        self.create_text(cx + 65, cy, text="E", fill=COLORS["text_secondary"],
                         font=("微软雅黑", 11))
        self.create_text(cx - 65, cy, text="W", fill=COLORS["text_secondary"],
                         font=("微软雅黑", 11))


class ControlButton(tk.Frame):
    def __init__(self, parent, text="", color=COLORS["accent"], width=80, height=50,
                 callback: Optional[Callable] = None, **kwargs):
        super().__init__(parent, bg=COLORS["card"], height=height, cursor="hand2",
                         highlightbackground=COLORS["border"], highlightthickness=1, **kwargs)
        self._text = text
        self._color = color
        self._btn_w = width
        self._btn_h = height
        self._callback = callback
        self._pressed = False
        self._hover = False
        self._btn = tk.Label(self, text=text, bg=COLORS["card"], fg=color,
                             font=("微软雅黑", 12, "bold"),
                             width=max(2, width // 10), height=max(1, height // 22),
                             relief=tk.FLAT, borderwidth=0, cursor="hand2")
        self._btn.pack(fill=tk.BOTH, expand=True, padx=2, pady=2)
        self._btn.bind("<ButtonPress-1>", self._on_press)
        self._btn.bind("<ButtonRelease-1>", self._on_release)
        self._btn.bind("<Enter>", self._on_enter)
        self._btn.bind("<Leave>", self._on_leave)
        self.bind("<ButtonPress-1>", self._on_press)
        self.bind("<ButtonRelease-1>", self._on_release)
        self.bind("<Enter>", self._on_enter)
        self.bind("<Leave>", self._on_leave)

    def _on_press(self, e):
        self._pressed = True
        self._btn.config(bg=self._color, fg="#FFFFFF", relief=tk.FLAT, borderwidth=0)

    def _on_release(self, e):
        self._pressed = False
        if self._hover:
            self._btn.config(bg=COLORS["accent_light"], fg=self._color, relief=tk.FLAT, borderwidth=0)
        else:
            self._btn.config(bg=COLORS["card"], fg=self._color, relief=tk.FLAT, borderwidth=0)
        if self._callback:
            self._callback()

    def _on_enter(self, e):
        self._hover = True
        if not self._pressed:
            self._btn.config(bg=COLORS["accent_light"], fg=self._color, relief=tk.FLAT, borderwidth=0)

    def _on_leave(self, e):
        self._hover = False
        self._pressed = False
        self._btn.config(bg=COLORS["card"], fg=self._color, relief=tk.FLAT, borderwidth=0)

    def update_appearance(self, text=None, color=None):
        if text is not None:
            self._text = text
            self._btn.config(text=text)
        if color is not None:
            self._color = color
            if not self._pressed and not self._hover:
                self._btn.config(fg=color)

    def flash_press(self):
        self._pressed = True
        self._btn.config(bg=self._color, fg="#FFFFFF", relief=tk.FLAT, borderwidth=0)

    def flash_release(self):
        self._pressed = False
        self._btn.config(bg=COLORS["card"], fg=self._color, relief=tk.FLAT, borderwidth=0)


class MainWindow(tk.Tk):
    def __init__(self, config: SystemConfig):
        super().__init__()
        self._config = config
        self._client = ModbusRTUClient(config.serial)
        self._tank = TankController(self._client, config)
        self._imu = IMUReader(self._client, config)
        self._attitude = AttitudeController(config.attitude, self._imu)
        self._connected = False
        self._disconnecting = False
        self._auto_stable = False
        self._auto_running = False  # 自动稳定线程运行标志
        self._auto_thread = None
        self._imu_running = False  # IMU轮询线程运行标志
        self._imu_thread = None
        self._key_states = {}

        self.title("升降网箱升降控制系统")
        self.geometry("1600x900")
        self.minsize(1280, 720)
        self.configure(bg=COLORS["bg"])
        self.state("zoomed")  # Windows最大化

        # 配置ttk深色主题样式
        self._setup_ttk_styles()

        self._build_ui()
        self._bind_keys()

        self._update_timer = None
        self._schedule_update()

    def _setup_ttk_styles(self):
        style = ttk.Style(self)
        style.theme_use("clam")

        # Combobox样式
        style.configure("TCombobox",
                         fieldbackground=COLORS["entry_bg"],
                         background=COLORS["card"],
                         foreground=COLORS["text"],
                         arrowcolor=COLORS["accent"],
                         borderwidth=1,
                         relief=tk.FLAT)
        style.map("TCombobox",
                   fieldbackground=[("readonly", COLORS["entry_bg"])],
                   selectbackground=[("readonly", COLORS["accent_light"])],
                   selectforeground=[("readonly", COLORS["text"])])

        # Notebook（选项卡）样式
        style.configure("TNotebook",
                         background=COLORS["card"],
                         borderwidth=0)
        style.configure("TNotebook.Tab",
                         background=COLORS["card_light"],
                         foreground=COLORS["text_secondary"],
                         padding=[12, 4],
                         font=("微软雅黑", 10))
        style.map("TNotebook.Tab",
                   background=[("selected", COLORS["card"])],
                   foreground=[("selected", COLORS["accent"])],
                   expand=[("selected", [0, 0, 0, 2])])

    def _build_ui(self):
        main_frame = tk.Frame(self, bg=COLORS["bg"])
        main_frame.pack(fill=tk.BOTH, expand=True, padx=8, pady=8)

        # === 顶部标题栏 ===
        self._build_title_bar(main_frame)

        # === 连接管理栏 ===
        self._build_connection_panel(main_frame)

        # === 主体区域（grid布局：右面板跨行到底部） ===
        body_frame = tk.Frame(main_frame, bg=COLORS["bg"])
        body_frame.pack(fill=tk.BOTH, expand=True, pady=(6, 0))
        body_frame.columnconfigure(0, minsize=360, weight=0)
        body_frame.columnconfigure(1, weight=1)
        body_frame.columnconfigure(2, minsize=400, weight=0)
        body_frame.rowconfigure(0, weight=1)
        body_frame.rowconfigure(1, weight=0)

        # 左面板：姿态监控
        left_frame = tk.Frame(body_frame, bg=COLORS["bg"], width=360)
        left_frame.grid(row=0, column=0, rowspan=1, sticky="nsew", padx=(0, 6))
        left_frame.pack_propagate(False)
        self._build_attitude_panel(left_frame)

        # 中央：3D模型视图
        center_frame = tk.Frame(body_frame, bg=COLORS["bg"])
        center_frame.grid(row=0, column=1, sticky="nsew", padx=6)
        self._build_3d_view(center_frame)

        # 右面板：键盘控制 + 顶视图 + 压载舱控制（跨两行，延伸到日志底部）
        right_frame = tk.Frame(body_frame, bg=COLORS["bg"], width=400)
        right_frame.grid(row=0, column=2, rowspan=2, sticky="nsew", padx=(6, 0))
        right_frame.pack_propagate(False)
        self._build_control_panel(right_frame)
        self._build_cage_view(right_frame)
        self._build_tank_buttons(right_frame)

        # 日志面板（左+中下方，右边缘和3D视图右边缘对齐）
        log_container = tk.Frame(body_frame, bg=COLORS["bg"])
        log_container.grid(row=1, column=0, columnspan=2, sticky="nsew", pady=(6, 0))
        self._build_log_panel(log_container)

    def _build_title_bar(self, parent):
        title_frame = tk.Frame(parent, bg=COLORS["card"], highlightbackground=COLORS["border_glow"],
                               highlightthickness=2)
        title_frame.pack(fill=tk.X, pady=(0, 6))

        # 左侧装饰线
        tk.Frame(title_frame, bg=COLORS["accent"], width=4, height=50).pack(side=tk.LEFT, padx=(12, 0), pady=10)

        # 标题文字
        tk.Label(title_frame, text="升降网箱升降控制系统",
                 bg=COLORS["card"], fg=COLORS["accent"],
                 font=("微软雅黑", 28, "bold")).pack(side=tk.LEFT, padx=16, pady=10)

        # 副标题
        tk.Label(title_frame, text="Cage Lifting Control System",
                 bg=COLORS["card"], fg=COLORS["text_dim"],
                 font=("微软雅黑", 12)).pack(side=tk.LEFT, padx=(0, 20), pady=10)

        # 右侧状态指示
        self._title_status = tk.Label(title_frame, text="● 离线",
                                       bg=COLORS["card"], fg=COLORS["danger"],
                                       font=("微软雅黑", 14, "bold"))
        self._title_status.pack(side=tk.RIGHT, padx=20, pady=10)

    def _build_3d_view(self, parent):
        card = self._card(parent, "3D 姿态视图", fill_y=True)
        container = tk.Frame(card, bg=COLORS["card"])
        container.pack(fill=tk.BOTH, expand=True, padx=12, pady=4)

        # 3D模型占位区域（正方形，后期替换为VTK/OpenGL控件）
        self._3d_placeholder = tk.Canvas(container, bg=COLORS["entry_bg"],
                                          highlightthickness=1,
                                          highlightbackground=COLORS["border"])
        self._3d_placeholder.pack(fill=tk.BOTH, expand=True, pady=4)

        # 在占位区域绘制提示文字和网格
        self._3d_placeholder.bind("<Configure>", self._on_3d_resize)

    def _on_3d_resize(self, event):
        canvas = self._3d_placeholder
        canvas.delete("all")
        w, h = event.width, event.height
        cx, cy = w / 2, h / 2

        # 绘制网格线
        grid_spacing = 40
        for x in range(0, w, grid_spacing):
            canvas.create_line(x, 0, x, h, fill=COLORS["separator"], width=1)
        for y in range(0, h, grid_spacing):
            canvas.create_line(0, y, w, y, fill=COLORS["separator"], width=1)

        # 绘制中心十字
        canvas.create_line(cx - 30, cy, cx + 30, cy, fill=COLORS["accent_dim"], width=1)
        canvas.create_line(cx, cy - 30, cx, cy + 30, fill=COLORS["accent_dim"], width=1)

        # 绘制占位提示
        canvas.create_text(cx, cy - 20, text="3D 姿态预览",
                           fill=COLORS["text_secondary"], font=("微软雅黑", 16, "bold"))
        canvas.create_text(cx, cy + 10, text="等待STL模型加载...",
                           fill=COLORS["text_dim"], font=("微软雅黑", 11))
        canvas.create_text(cx, cy + 35, text="将显示网箱在水中的实时姿态",
                           fill=COLORS["text_dim"], font=("微软雅黑", 10))

    def _card(self, parent, title="", fill_y=False):
        frame = tk.Frame(parent, bg=COLORS["card"], highlightbackground=COLORS["border"],
                         highlightthickness=1)
        if fill_y:
            frame.pack(fill=tk.BOTH, expand=True, pady=(0, 6), ipady=4, ipadx=6)
        else:
            frame.pack(fill=tk.X, pady=(0, 6), ipady=4, ipadx=6)

        if title:
            header = tk.Frame(frame, bg=COLORS["card"])
            header.pack(fill=tk.X, padx=12, pady=(8, 4))
            tk.Label(header, text=title, bg=COLORS["card"], fg=COLORS["accent"],
                     font=("微软雅黑", 14, "bold")).pack(side=tk.LEFT)
            tk.Frame(header, bg=COLORS["accent_dim"], height=1).pack(side=tk.LEFT, fill=tk.X,
                                                                   expand=True, padx=(8, 0), pady=6)
        return frame

    def _build_connection_panel(self, parent):
        card = self._card(parent, "连接管理")
        ctrl = tk.Frame(card, bg=COLORS["card"])
        ctrl.pack(fill=tk.X, padx=12, pady=4)

        self._serial_var = tk.StringVar(value=self._config.serial.port)
        self._baud_var = tk.StringVar(value=str(self._config.serial.baudrate))
        self._parity_var = tk.StringVar(value=self._config.serial.parity)

        tk.Label(ctrl, text="串口:", bg=COLORS["card"], fg=COLORS["text"],
                 font=("微软雅黑", 12)).grid(row=0, column=0, padx=(0, 4))

        self._serial_entry = ttk.Combobox(ctrl, textvariable=self._serial_var, width=10,
                                           values=self._get_available_ports())
        self._serial_entry.grid(row=0, column=1, padx=(0, 4))

        self._refresh_btn = ControlButton(ctrl, "⟳", COLORS["accent"], 36, 36,
                                           callback=self._refresh_ports)
        self._refresh_btn.grid(row=0, column=2, padx=(0, 8))

        tk.Label(ctrl, text="波特率:", bg=COLORS["card"], fg=COLORS["text"],
                 font=("微软雅黑", 12)).grid(row=0, column=3, padx=(0, 4))

        baud_entry = ttk.Combobox(ctrl, textvariable=self._baud_var, width=7,
                                   values=["9600", "19200", "38400", "115200"])
        baud_entry.grid(row=0, column=4, padx=(0, 12))

        tk.Label(ctrl, text="校验:", bg=COLORS["card"], fg=COLORS["text"],
                 font=("微软雅黑", 12)).grid(row=0, column=5, padx=(0, 4))

        parity_entry = ttk.Combobox(ctrl, textvariable=self._parity_var, width=4,
                                     values=["N", "E", "O"])
        parity_entry.grid(row=0, column=6, padx=(0, 12))

        self._connect_btn = ControlButton(ctrl, "连接", COLORS["accent"], 90, 40,
                                           callback=self._toggle_connection)
        self._connect_btn.grid(row=0, column=7, padx=(8, 0))

        self._status_label = tk.Label(ctrl, text="● 未连接", bg=COLORS["card"],
                                       fg=COLORS["danger"], font=("微软雅黑", 12))
        self._status_label.grid(row=0, column=8, padx=(12, 0))

    def _get_available_ports(self) -> list:
        """获取系统可用串口列表"""
        ports = [p.device for p in serial.tools.list_ports.comports()]
        if not ports:
            ports = ["COM1", "COM2", "COM3"]
        return sorted(ports)

    def _refresh_ports(self):
        """刷新串口列表"""
        ports = self._get_available_ports()
        self._serial_entry.config(values=ports)
        if ports and self._serial_var.get() not in ports:
            self._serial_var.set(ports[0])

    def _build_attitude_panel(self, parent):
        card = self._card(parent, "姿态监控", fill_y=True)
        container = tk.Frame(card, bg=COLORS["card"])
        container.pack(fill=tk.BOTH, expand=True, padx=8, pady=4)

        self._attitude_indicator = AttitudeIndicator(container, size=240)
        self._attitude_indicator.pack(pady=4)

        gauge_row = tk.Frame(container, bg=COLORS["card"])
        gauge_row.pack(fill=tk.X, pady=(4, 0))

        pitch_frame = tk.Frame(gauge_row, bg=COLORS["card"])
        pitch_frame.pack(side=tk.LEFT, expand=True, fill=tk.X)
        tk.Label(pitch_frame, text="PITCH", bg=COLORS["card"], fg=COLORS["pitch_color"],
                 font=("微软雅黑", 14, "bold")).pack()
        self._pitch_value = tk.Label(pitch_frame, text="+0.00°", bg=COLORS["card"],
                                      fg=COLORS["pitch_color"],
                                      font=("微软雅黑", 20, "bold"))
        self._pitch_value.pack()

        sep1 = tk.Frame(gauge_row, bg=COLORS["border"], width=1)
        sep1.pack(side=tk.LEFT, fill=tk.Y, padx=4, pady=4)

        roll_frame = tk.Frame(gauge_row, bg=COLORS["card"])
        roll_frame.pack(side=tk.LEFT, expand=True, fill=tk.X)
        tk.Label(roll_frame, text="ROLL", bg=COLORS["card"], fg=COLORS["roll_color"],
                 font=("微软雅黑", 14, "bold")).pack()
        self._roll_value = tk.Label(roll_frame, text="+0.00°", bg=COLORS["card"],
                                     fg=COLORS["roll_color"],
                                     font=("微软雅黑", 20, "bold"))
        self._roll_value.pack()

        sep2 = tk.Frame(gauge_row, bg=COLORS["border"], width=1)
        sep2.pack(side=tk.LEFT, fill=tk.Y, padx=4, pady=4)

        yaw_frame = tk.Frame(gauge_row, bg=COLORS["card"])
        yaw_frame.pack(side=tk.LEFT, expand=True, fill=tk.X)
        tk.Label(yaw_frame, text="ACC-Z", bg=COLORS["card"], fg=COLORS["glow_cyan"],
                 font=("微软雅黑", 14, "bold")).pack()
        self._accz_value = tk.Label(yaw_frame, text="+0.0000g", bg=COLORS["card"],
                                    fg=COLORS["glow_cyan"],
                                    font=("微软雅黑", 18, "bold"))
        self._accz_value.pack()

        auto_frame = tk.Frame(container, bg=COLORS["card"])
        auto_frame.pack(pady=(12, 4))
        self._auto_btn = ControlButton(auto_frame, "自动稳定: 关", COLORS["accent"], 200, 46,
                                        callback=self._toggle_auto)
        self._auto_btn.pack()

        # 参数配置按钮（40px间距）
        params_frame = tk.Frame(container, bg=COLORS["card"])
        params_frame.pack(pady=(40, 4))
        self._params_btn = ControlButton(params_frame, "参数配置", COLORS["roll_color"], 200, 46,
                                          callback=self._show_settings_dialog)
        self._params_btn.pack()

    def _build_control_panel(self, parent):
        card = self._card(parent, "键盘控制 (W/A/S/D/Q/Z/空格)")
        ctrl = tk.Frame(card, bg=COLORS["card"])
        ctrl.pack(padx=12, pady=4)

        btn_w, btn_h = 100, 55
        self._key_buttons = {}

        row1 = tk.Frame(ctrl, bg=COLORS["card"])
        row1.pack(pady=2)
        self._key_buttons["w"] = ControlButton(row1, "W 前倾", COLORS["pitch_color"], btn_w, btn_h,
                      lambda: self._on_key_action("w"))
        self._key_buttons["w"].pack(side=tk.LEFT, padx=4)

        row2 = tk.Frame(ctrl, bg=COLORS["card"])
        row2.pack(pady=2)
        self._key_buttons["a"] = ControlButton(row2, "A 左倾", COLORS["roll_color"], btn_w, btn_h,
                      lambda: self._on_key_action("a"))
        self._key_buttons["a"].pack(side=tk.LEFT, padx=4)
        self._key_buttons[" "] = ControlButton(row2, "停止", COLORS["danger"], btn_w, btn_h,
                      lambda: self._on_key_action(" "))
        self._key_buttons[" "].pack(side=tk.LEFT, padx=4)
        self._key_buttons["d"] = ControlButton(row2, "D 右倾", COLORS["roll_color"], btn_w, btn_h,
                      lambda: self._on_key_action("d"))
        self._key_buttons["d"].pack(side=tk.LEFT, padx=4)

        row3 = tk.Frame(ctrl, bg=COLORS["card"])
        row3.pack(pady=2)
        self._key_buttons["s"] = ControlButton(row3, "S 后仰", COLORS["pitch_color"], btn_w, btn_h,
                      lambda: self._on_key_action("s"))
        self._key_buttons["s"].pack(side=tk.LEFT, padx=4)

        row4 = tk.Frame(ctrl, bg=COLORS["card"])
        row4.pack(pady=(8, 2))
        self._key_buttons["q"] = ControlButton(row4, "Q 上浮", COLORS["success"], btn_w, btn_h,
                      lambda: self._on_key_action("q"))
        self._key_buttons["q"].pack(side=tk.LEFT, padx=4)
        self._key_buttons["z"] = ControlButton(row4, "Z 下潜", COLORS["warning"], btn_w, btn_h,
                      lambda: self._on_key_action("z"))
        self._key_buttons["z"].pack(side=tk.LEFT, padx=4)
        self._key_buttons["space"] = ControlButton(row4, "紧急停止", COLORS["danger"], 130, btn_h,
                      lambda: self._on_key_action(" "))
        self._key_buttons["space"].pack(side=tk.LEFT, padx=4)

    def _build_cage_view(self, parent):
        card = self._card(parent, "压载舱状态")
        container = tk.Frame(card, bg=COLORS["card"])
        container.pack(fill=tk.X, padx=8, pady=4)
        self._cage_top_view = CageTopView(container, size=190)
        self._cage_top_view.pack()

    def _build_tank_buttons(self, parent):
        card = self._card(parent, "压载舱控制", fill_y=True)
        container = tk.Frame(card, bg=COLORS["card"])
        container.pack(fill=tk.BOTH, expand=True, padx=8, pady=4)

        self._tank_buttons = {}
        from tank_controller import TANK_NAMES
        for tid in TankId:
            name = TANK_NAMES[tid]
            f = tk.Frame(container, bg=COLORS["card"])
            f.pack(pady=2)
            tk.Label(f, text=f"{name}舱:", bg=COLORS["card"], fg=COLORS["text"],
                     font=("微软雅黑", 10, "bold")).pack(side=tk.LEFT, padx=(0, 4))
            ControlButton(f, "排水", COLORS["drain"], 60, 26,
                          lambda t=tid: self._async_set_pump(t, PumpAction.DRAIN)).pack(side=tk.LEFT, padx=2)
            ControlButton(f, "注水", COLORS["fill"], 60, 26,
                          lambda t=tid: self._async_set_pump(t, PumpAction.FILL)).pack(side=tk.LEFT, padx=2)
            ControlButton(f, "停止", COLORS["stop"], 48, 26,
                          lambda t=tid: self._async_set_pump(t, PumpAction.STOP)).pack(side=tk.LEFT, padx=2)

    def _show_settings_dialog(self):
        dialog = tk.Toplevel(self)
        dialog.title("参数配置")
        dialog.configure(bg=COLORS["bg"])
        dialog.geometry("520x580")
        dialog.resizable(False, False)
        dialog.transient(self)
        dialog.grab_set()

        # 标题
        tk.Label(dialog, text="参数配置", bg=COLORS["bg"], fg=COLORS["accent"],
                 font=("微软雅黑", 20, "bold")).pack(pady=(16, 8))

        notebook = ttk.Notebook(dialog)
        notebook.pack(fill=tk.BOTH, expand=True, padx=16, pady=8)

        # PID选项卡
        pid_frame = tk.Frame(notebook, bg=COLORS["card"])
        notebook.add(pid_frame, text="  PID参数  ")
        self._build_pid_tab(pid_frame)

        # 目标角度选项卡
        target_frame = tk.Frame(notebook, bg=COLORS["card"])
        notebook.add(target_frame, text="  目标角度  ")
        self._build_target_tab(target_frame)

        # 地址选项卡
        addr_frame = tk.Frame(notebook, bg=COLORS["card"])
        notebook.add(addr_frame, text="  设备地址  ")
        self._build_addr_tab(addr_frame)

        # 关闭按钮
        btn_frame = tk.Frame(dialog, bg=COLORS["bg"])
        btn_frame.pack(pady=(8, 16))
        ControlButton(btn_frame, "关闭", COLORS["accent"], 120, 40,
                      dialog.destroy).pack()

    def _build_pid_tab(self, parent):
        axes = [("pitch", "俯仰轴"), ("roll", "横滚轴")]
        self._pid_vars = {}

        for axis_key, axis_name in axes:
            frame = tk.LabelFrame(parent, text=axis_name, bg=COLORS["card"],
                                   fg=COLORS["accent"], font=("微软雅黑", 11, "bold"),
                                   highlightbackground=COLORS["border"], highlightthickness=1)
            frame.pack(fill=tk.X, padx=8, pady=4, ipady=4)

            params = getattr(self._config.attitude, f"{axis_key}_pid")
            vars_dict = {}
            for i, (pname, pval) in enumerate([("Kp", params.kp), ("Ki", params.ki), ("Kd", params.kd)]):
                tk.Label(frame, text=pname, bg=COLORS["card"], fg=COLORS["accent"],
                         font=("微软雅黑", 12)).grid(row=0, column=i * 2, padx=(8, 2))
                var = tk.StringVar(value=f"{pval}")
                vars_dict[pname] = var
                entry = tk.Entry(frame, textvariable=var, width=6, font=("微软雅黑", 12),
                                 justify=tk.CENTER, bg=COLORS["entry_bg"], fg=COLORS["text"],
                                 insertbackground=COLORS["text"], relief=tk.FLAT,
                                 highlightbackground=COLORS["border"], highlightthickness=1)
                entry.grid(row=0, column=i * 2 + 1, padx=(0, 8))

            self._pid_vars[axis_key] = vars_dict

        btn_frame = tk.Frame(parent, bg=COLORS["card"])
        btn_frame.pack(fill=tk.X, padx=8, pady=8)
        ControlButton(btn_frame, "应用PID参数", COLORS["accent"], 130, 36,
                      self._apply_pid).pack(side=tk.LEFT)

    def _build_target_tab(self, parent):
        target_frame = tk.Frame(parent, bg=COLORS["card"])
        target_frame.pack(fill=tk.X, padx=16, pady=16)

        tk.Label(target_frame, text="目标Pitch:", bg=COLORS["card"], fg=COLORS["text"],
                 font=("微软雅黑", 12)).pack(anchor="w", pady=(0, 4))
        self._target_pitch_var = tk.StringVar(value="0.0")
        tk.Entry(target_frame, textvariable=self._target_pitch_var, width=10,
                 font=("微软雅黑", 14), justify=tk.CENTER,
                 bg=COLORS["entry_bg"], fg=COLORS["text"],
                 insertbackground=COLORS["text"], relief=tk.FLAT,
                 highlightbackground=COLORS["border"], highlightthickness=1).pack(anchor="w", pady=(0, 12))

        tk.Label(target_frame, text="目标Roll:", bg=COLORS["card"], fg=COLORS["text"],
                 font=("微软雅黑", 12)).pack(anchor="w", pady=(0, 4))
        self._target_roll_var = tk.StringVar(value="0.0")
        tk.Entry(target_frame, textvariable=self._target_roll_var, width=10,
                 font=("微软雅黑", 14), justify=tk.CENTER,
                 bg=COLORS["entry_bg"], fg=COLORS["text"],
                 insertbackground=COLORS["text"], relief=tk.FLAT,
                 highlightbackground=COLORS["border"], highlightthickness=1).pack(anchor="w", pady=(0, 16))

        ControlButton(target_frame, "应用目标角度", COLORS["accent"], 140, 36,
                      self._apply_target).pack(anchor="w")

    def _build_addr_tab(self, parent):
        self._addr_vars = {}
        from tank_controller import TANK_NAMES

        container = tk.Frame(parent, bg=COLORS["card"])
        container.pack(fill=tk.X, padx=16, pady=12)

        for tid in TankId:
            name = TANK_NAMES[tid]
            dev = self._config.tanks[tid]
            frame = tk.Frame(container, bg=COLORS["card"])
            frame.pack(fill=tk.X, pady=3)

            tk.Label(frame, text=f"{name}舱:", bg=COLORS["card"], fg=COLORS["text"],
                     font=("微软雅黑", 12), width=5, anchor="e").pack(side=tk.LEFT)
            var = tk.StringVar(value=str(dev.address))
            self._addr_vars[tid] = var
            tk.Entry(frame, textvariable=var, width=4, font=("微软雅黑", 12),
                     justify=tk.CENTER, bg=COLORS["entry_bg"], fg=COLORS["text"],
                     insertbackground=COLORS["text"], relief=tk.FLAT,
                     highlightbackground=COLORS["border"], highlightthickness=1).pack(side=tk.LEFT, padx=4)

        imu_frame = tk.Frame(container, bg=COLORS["card"])
        imu_frame.pack(fill=tk.X, pady=3)
        tk.Label(imu_frame, text="IMU:", bg=COLORS["card"], fg=COLORS["text"],
                 font=("微软雅黑", 12), width=5, anchor="e").pack(side=tk.LEFT)
        self._imu_addr_var = tk.StringVar(value=str(self._config.imu.address))
        tk.Entry(imu_frame, textvariable=self._imu_addr_var, width=4,
                 font=("微软雅黑", 12), justify=tk.CENTER,
                 bg=COLORS["entry_bg"], fg=COLORS["text"],
                 insertbackground=COLORS["text"], relief=tk.FLAT,
                 highlightbackground=COLORS["border"], highlightthickness=1).pack(side=tk.LEFT, padx=4)
        tk.Label(imu_frame, text="(0x00)", bg=COLORS["card"], fg=COLORS["text_secondary"],
                 font=("微软雅黑", 10)).pack(side=tk.LEFT)

        btn_frame = tk.Frame(container, bg=COLORS["card"])
        btn_frame.pack(fill=tk.X, pady=(12, 0))
        ControlButton(btn_frame, "应用地址", COLORS["accent"], 100, 34,
                      self._apply_addresses).pack(side=tk.LEFT)

    def _build_log_panel(self, parent):
        card = self._card(parent, "通信日志")
        container = tk.Frame(card, bg=COLORS["card"])
        container.pack(fill=tk.X, padx=8, pady=4)

        log_frame = tk.Frame(container, bg=COLORS["entry_bg"], height=80)
        log_frame.pack(fill=tk.X)
        log_frame.pack_propagate(False)

        self._log_text = tk.Text(log_frame, bg=COLORS["entry_bg"], fg=COLORS["text"],
                                  font=("微软雅黑", 9), height=3,
                                  relief=tk.FLAT, wrap=tk.WORD,
                                  state=tk.DISABLED, cursor="arrow",
                                  insertbackground=COLORS["text"],
                                  selectbackground=COLORS["accent_light"])
        scrollbar = tk.Scrollbar(log_frame, command=self._log_text.yview,
                                  bg=COLORS["entry_bg"], troughcolor=COLORS["entry_bg"])
        self._log_text.config(yscrollcommand=scrollbar.set)

        self._log_text.tag_configure("TX", foreground=COLORS["success"])
        self._log_text.tag_configure("RX", foreground=COLORS["accent"])
        self._log_text.tag_configure("ERR", foreground=COLORS["danger"])
        self._log_text.tag_configure("WARN", foreground=COLORS["warning"])
        self._log_text.tag_configure("LOG", foreground=COLORS["text"])
        self._log_text.tag_configure("INFO", foreground=COLORS["roll_color"])
        self._log_text.tag_configure("TIME", foreground=COLORS["text_dim"])

        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        self._log_text.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        btn_row = tk.Frame(container, bg=COLORS["card"])
        btn_row.pack(fill=tk.X, pady=(4, 0))
        ControlButton(btn_row, "清空日志", COLORS["text_secondary"], 80, 26,
                      self._clear_log).pack(side=tk.LEFT)
        self._log_paused = False
        self._pause_btn = ControlButton(btn_row, "暂停滚动", COLORS["text_secondary"], 80, 26,
                                         self._toggle_log_pause)
        self._pause_btn.pack(side=tk.LEFT, padx=4)

        self._client.set_log_callback(self._on_modbus_log)
        self._imu.set_log_callback(self._on_modbus_log)
        self._log_max_lines = 500

        gui_handler = GUILogHandler(self._on_modbus_log)
        gui_handler.setFormatter(logging.Formatter("%(name)s: %(message)s"))
        logging.getLogger().addHandler(gui_handler)

    def _on_modbus_log(self, direction: str, message: str):
        try:
            self.after(0, self._append_log, direction, message)
        except Exception:
            pass

    def _append_log(self, direction: str, message: str):
        import datetime
        ts = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
        tag = direction if direction in ("TX", "RX", "ERR", "WARN", "LOG") else "INFO"

        direction_map = {
            "TX": "TX >>",
            "RX": "RX <<",
            "ERR": "ERR!!",
            "WARN": "WARN >",
            "LOG": "LOG  >",
            "INFO": "INFO ",
        }
        prefix = direction_map.get(direction, direction)

        self._log_text.config(state=tk.NORMAL)
        self._log_text.insert(tk.END, f"[{ts}] ", "TIME")
        self._log_text.insert(tk.END, f"{prefix} ", tag)
        self._log_text.insert(tk.END, f"{message}\n")

        line_count = int(self._log_text.index("end-1c").split(".")[0])
        if line_count > self._log_max_lines:
            self._log_text.delete("1.0", f"{line_count - self._log_max_lines}.0")

        if not self._log_paused:
            self._log_text.see(tk.END)
        self._log_text.config(state=tk.DISABLED)

    def _clear_log(self):
        self._log_text.config(state=tk.NORMAL)
        self._log_text.delete("1.0", tk.END)
        self._log_text.config(state=tk.DISABLED)

    def _toggle_log_pause(self):
        self._log_paused = not self._log_paused
        if self._log_paused:
            self._pause_btn.update_appearance(text="恢复滚动", color=COLORS["accent"])
        else:
            self._pause_btn.update_appearance(text="暂停滚动", color=COLORS["text_secondary"])
            self._log_text.config(state=tk.NORMAL)
            self._log_text.see(tk.END)
            self._log_text.config(state=tk.DISABLED)

    def _bind_keys(self):
        self.bind_all("<KeyPress>", self._on_key_press)
        self.bind_all("<KeyRelease>", self._on_key_release)
        self.focus_set()

    def _on_key_press(self, event):
        focus_widget = self.focus_get()
        if focus_widget and isinstance(focus_widget, (tk.Entry, ttk.Combobox)):
            return
        key = event.keysym.lower()
        if key == "space":
            key = " "
        if key in self._key_states and self._key_states[key]:
            return
        self._key_states[key] = True
        btn_key = "space" if key == " " else key
        if btn_key in self._key_buttons:
            self._key_buttons[btn_key].flash_press()
        self._on_key_action(key)

    def _on_key_release(self, event):
        focus_widget = self.focus_get()
        if focus_widget and isinstance(focus_widget, (tk.Entry, ttk.Combobox)):
            return
        key = event.keysym.lower()
        if key == "space":
            key = " "
        self._key_states[key] = False
        btn_key = "space" if key == " " else key
        if btn_key in self._key_buttons:
            self._key_buttons[btn_key].flash_release()

    def _on_key_action(self, key: str):
        if not self._connected and key not in (" ",):
            return
        if key == " ":
            # 紧急停止：停止自动稳定 + 所有泵停止
            if self._auto_stable:
                self._auto_stable = False
                self._stop_auto_stable()
                self._auto_btn.update_appearance(text="自动稳定: 关", color=COLORS["accent"])
            # 后台线程发送停止命令
            def _do_emergency():
                try:
                    self._tank.emergency_stop()
                except Exception as e:
                    logger.error(f"紧急停止异常: {e}")
                    self.after(0, self._append_log, "ERR", f"紧急停止异常: {e}")
            threading.Thread(target=_do_emergency, daemon=True).start()
            self._update_tank_display()
            self.focus_set()
        elif key in ("q", "z"):
            # Q/Z 上浮下潜：自动稳定开启时也允许（后台线程发送）
            def _do_qz():
                try:
                    self._tank.apply_keyboard_action(key)
                except Exception as e:
                    logger.error(f"键盘控制异常: {e}")
                    self.after(0, self._append_log, "ERR", f"键盘控制异常: {e}")
            threading.Thread(target=_do_qz, daemon=True).start()
            self._update_tank_display()
            self.focus_set()
        elif key in ("w", "a", "s", "d"):
            # WASD 姿态控制：自动稳定开启时禁用
            if self._auto_stable:
                self._append_log("WARN", "自动稳定模式下WASD已禁用，仅支持Q/Z/Space")
                return
            def _do_wasd():
                try:
                    self._tank.apply_keyboard_action(key)
                except Exception as e:
                    logger.error(f"键盘控制异常: {e}")
                    self.after(0, self._append_log, "ERR", f"键盘控制异常: {e}")
            threading.Thread(target=_do_wasd, daemon=True).start()
            self._update_tank_display()
            self.focus_set()

    def _toggle_connection(self):
        if self._disconnecting:
            return
        if self._connected:
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        self._config.serial.port = self._serial_var.get()
        self._config.serial.baudrate = int(self._baud_var.get())
        self._config.serial.parity = self._parity_var.get()

        if self._client.connect():
            self._connected = True
            self._status_label.config(text="● 已连接", fg=COLORS["success"])
            self._title_status.config(text="● 在线", fg=COLORS["success"])
            self._connect_btn.update_appearance(text="断开", color=COLORS["danger"])
            self._append_log("INFO", f"串口已连接: {self._config.serial.port} @ {self._config.serial.baudrate}")

            # 启动IMU轮询（2秒周期，仅读取数据不控制）
            self._start_imu_polling()

            # 测试发送：用send_control发送停止指令到地址1，验证串口输出
            def _test_send():
                try:
                    ok = self._client.send_control(1, 0x00)
                    if ok:
                        self.after(0, self._append_log, "INFO", "测试发送Addr1停止指令成功")
                    else:
                        self.after(0, self._append_log, "ERR", "测试发送Addr1停止指令失败，请检查串口")
                except Exception as e:
                    self.after(0, self._append_log, "ERR", f"测试发送异常: {e}")

            threading.Thread(target=_test_send, daemon=True).start()
        else:
            self._status_label.config(text="● 连接失败", fg=COLORS["danger"])
            self._title_status.config(text="● 离线", fg=COLORS["danger"])
            self._append_log("ERR", f"无法打开串口 {self._config.serial.port}")

    def _disconnect(self):
        if not self._connected or self._disconnecting:
            return
        self._disconnecting = True
        self._connected = False
        self._status_label.config(text="● 断开中...", fg=COLORS["warning"])
        self._title_status.config(text="● 断开中...", fg=COLORS["warning"])
        self._connect_btn.update_appearance(text="断开中...", color=COLORS["warning"])

        def _do_disconnect():
            try:
                # 先停止所有后台线程
                self._auto_running = False
                self._imu_running = False
                # 直接关闭串口，不发stop命令（避免总线锁死导致卡住）
                self._client.disconnect()
            except Exception as e:
                logger.error(f"断开连接异常: {e}")
            self.after(0, self._on_disconnect_done)

        threading.Thread(target=_do_disconnect, daemon=True).start()

    def _on_disconnect_done(self):
        self._disconnecting = False
        self._status_label.config(text="● 未连接", fg=COLORS["danger"])
        self._title_status.config(text="● 离线", fg=COLORS["danger"])
        self._connect_btn.update_appearance(text="连接", color=COLORS["accent"])

    def _toggle_auto(self):
        self._auto_stable = not self._auto_stable
        if self._auto_stable:
            self._attitude.enable()
            if self._connected:
                self._start_auto_stable()
            self._auto_btn.update_appearance(text="自动稳定: 开", color=COLORS["success"])
        else:
            self._attitude.disable()
            self._stop_auto_stable()
            self._auto_btn.update_appearance(text="自动稳定: 关", color=COLORS["accent"])

    def _start_auto_stable(self):
        """启动自动稳定线程：单线程顺序执行IMU读取→PID计算→控制发送"""
        if self._auto_running:
            return
        # 检查IMU数据是否可用
        if self._imu.last_update <= 0:
            self._append_log("WARN", "IMU数据尚未获取，自动稳定可能无法正常工作")
        self._auto_running = True
        self._auto_thread = threading.Thread(target=self._auto_stable_loop, daemon=True)
        self._auto_thread.start()
        self._append_log("INFO", "自动稳定已启用（单线程总线访问）")

    def _stop_auto_stable(self):
        """停止自动稳定线程"""
        self._auto_running = False
        self._auto_thread = None
        self._append_log("INFO", "自动稳定已禁用")

    def _start_imu_polling(self):
        """启动IMU轮询线程：仅读取数据更新GUI，不发送控制命令
        2秒周期，与自动稳定互不干扰（自动稳定开启时此线程暂停IMU读取）
        """
        if self._imu_running:
            return
        self._imu_running = True
        self._imu_thread = threading.Thread(target=self._imu_poll_loop, daemon=True)
        self._imu_thread.start()
        self._append_log("INFO", "IMU轮询已启动(2s周期)")

    def _stop_imu_polling(self):
        """停止IMU轮询线程"""
        self._imu_running = False
        self._imu_thread = None

    def _imu_poll_loop(self):
        """IMU轮询循环：仅读取数据，不控制
        自动稳定开启时跳过读取（由auto_stable_loop负责）
        """
        while self._imu_running and self._connected:
            # 自动稳定开启时，由auto_stable_loop负责IMU读取，此处跳过
            if self._auto_running:
                time.sleep(0.5)
                continue
            try:
                self._imu.read_once()
            except Exception as e:
                self.after(0, self._append_log, "ERR", f"IMU读取失败: {e}")
            # 2秒周期
            for _ in range(50):  # 50 × 10ms = 500ms
                if not self._imu_running or not self._connected:
                    break
                time.sleep(0.01)

    def _auto_stable_loop(self):
        """自动稳定主循环（在后台线程运行）
        单线程顺序执行：IMU读取 → PID计算 → 控制发送
        所有总线访问在此线程内顺序完成，无锁争用
        """
        imu_errors = 0
        loop_count = 0
        while self._auto_running and self._connected:
            loop_count += 1
            try:
                self._imu.read_once()
                imu_errors = 0
            except Exception as e:
                imu_errors += 1
                if imu_errors <= 3 or imu_errors % 20 == 0:
                    self.after(0, self._append_log, "ERR", f"IMU读取失败: {e}")

            # 2. PID计算
            pitch_out, roll_out = self._attitude.compute()

            # 每5个循环输出一次PID状态日志，避免刷屏
            if loop_count % 5 == 0:
                pitch, roll, _ = self._imu.get_angles()
                self.after(0, self._append_log, "LOG",
                           f"PID: P={pitch:+.1f}° R={roll:+.1f}° → "
                           f"out=({pitch_out:+.3f}, {roll_out:+.3f})")

            # 3. 发送控制帧（send_control内部获取总线锁，send-and-read）
            self._tank.apply_attitude_output(pitch_out, roll_out)

            # 4. 更新GUI显示（通过after回到主线程）
            self.after(0, self._update_tank_display)

            # 5. 等待下一周期（分段sleep，便于快速响应停止）
            for _ in range(50):  # 50 × 10ms = 500ms  # 200 × 10ms = 2000ms，水下网箱姿态变化慢，留足总线控制时间
                if not self._auto_running or not self._connected:
                    break
                time.sleep(0.01)

    def _apply_pid(self):
        try:
            for axis_key in ("pitch", "roll"):
                params = getattr(self._config.attitude, f"{axis_key}_pid")
                params.kp = float(self._pid_vars[axis_key]["Kp"].get())
                params.ki = float(self._pid_vars[axis_key]["Ki"].get())
                params.kd = float(self._pid_vars[axis_key]["Kd"].get())
            self._attitude._pitch_pid = type(self._attitude._pitch_pid)(
                self._config.attitude.pitch_pid)
            self._attitude._roll_pid = type(self._attitude._roll_pid)(
                self._config.attitude.roll_pid)
            logger.info("PID参数已更新")
        except ValueError:
            logger.error("PID参数格式错误")

    def _apply_target(self):
        try:
            self._config.attitude.target_pitch = float(self._target_pitch_var.get())
            self._config.attitude.target_roll = float(self._target_roll_var.get())
        except ValueError:
            logger.error("目标角度格式错误")

    def _apply_addresses(self):
        try:
            for tid in TankId:
                self._config.tanks[tid].address = int(self._addr_vars[tid].get())
            self._config.imu.address = int(self._imu_addr_var.get())
            logger.info("设备地址已更新")
        except ValueError:
            logger.error("地址格式错误")

    def _async_set_pump(self, tank_id, action):
        """水泵控制（后台线程发送，避免主线程等锁卡GUI）"""
        if not self._connected:
            return
        if self._auto_stable:
            self._append_log("WARN", "自动稳定模式下手动控制已禁用")
            return
        threading.Thread(target=self._do_set_pump, args=(tank_id, action), daemon=True).start()

    def _do_set_pump(self, tank_id, action):
        """在后台线程执行水泵控制"""
        try:
            self._tank.set_pump(tank_id, action)
        except Exception as e:
            logger.error(f"水泵控制异常: {e}")
            self.after(0, self._append_log, "ERR", f"水泵控制异常: {e}")
        self.after(0, self._update_tank_display)

    def _schedule_update(self):
        self._update_loop()

    def _update_loop(self):
        # 仅更新GUI显示，不发送任何总线命令
        # 自动稳定的IMU读取和控制发送在_auto_stable_loop中完成
        if self._connected:
            pitch, roll, _ = self._imu.get_angles()
            acc_x, acc_y, acc_z = self._imu.get_accel()
            self._attitude_indicator.update_angles(pitch, roll, acc_z)
            self._pitch_value.config(text=f"{pitch:+.2f}°")
            self._roll_value.config(text=f"{roll:+.2f}°")
            self._accz_value.config(text=f"{acc_z:+.4f}g")

        self._update_tank_display()

        self._update_timer = self.after(100, self._update_loop)

    def _update_tank_display(self):
        states = self._tank.get_all_states()
        self._cage_top_view.set_states(states)

    def destroy(self):
        if self._update_timer:
            self.after_cancel(self._update_timer)
        self._auto_running = False
        self._imu_running = False
        if self._connected:
            self._connected = False
            self._client.disconnect()
        super().destroy()
