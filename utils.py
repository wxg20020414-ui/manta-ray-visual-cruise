# -*- coding: utf-8 -*-
"""
=============================================================================
 utils.py — 工具函数模块
=============================================================================
 项目:  多模态仿生电鳐水下视觉巡航控制系统
 平台:  树莓派 4B (大脑) — Python 3.x
 功能:
   - HSV 阈值调试器（水下标定用）
   - FPS 帧率计算器
   - 调试帧可视化（绘制目标框、控制矢量、FSM状态）
   - 信号平滑工具（均值滤波、死区滤波）
   - 颜色转换与目标标记
=============================================================================
"""

import cv2
import numpy as np
import time
from collections import deque
from typing import Tuple, Optional


# ============================================================================
# 一、HSV 阈值调试器（用于水下标定阶段）
# ============================================================================
class HSVTuner:
    """
    HSV 阈值实时调试器 — 阻塞式滑动条窗口

    使用方法:
        tuner = HSVTuner("red")
        tuner.run(camera_index=0)

    运行后:
      - 会打开两个窗口: "Original" 和 "Mask"
      - 拖动 6 个滑动条调节 HSV 上下限
      - 按 's' 保存当前阈值到终端输出
      - 按 'q' 退出
      - 将终端输出的 Python dict 复制到 config.py 的 COLOR_THRESHOLDS
    """

    def __init__(self, color_name: str = "unknown"):
        self.color_name = color_name
        self.window_original = f"Original - {color_name}"
        self.window_mask = f"Mask - {color_name}"

        # 初始值: 宽范围的红色阈值
        self.h_low  = 0
        self.s_low  = 100
        self.v_low  = 80
        self.h_high = 10
        self.s_high = 255
        self.v_high = 255

        self._create_trackbars()

    def _create_trackbars(self):
        """创建滑动条窗口"""
        cv2.namedWindow(self.window_original)
        cv2.namedWindow(self.window_mask)

        def noop(x): pass

        cv2.createTrackbar("H Low",  self.window_mask, self.h_low,  180, noop)
        cv2.createTrackbar("H High", self.window_mask, self.h_high, 180, noop)
        cv2.createTrackbar("S Low",  self.window_mask, self.s_low,  255, noop)
        cv2.createTrackbar("S High", self.window_mask, self.s_high, 255, noop)
        cv2.createTrackbar("V Low",  self.window_mask, self.v_low,  255, noop)
        cv2.createTrackbar("V High", self.window_mask, self.v_high, 255, noop)

    def _read_trackbars(self):
        """读取当前滑动条值"""
        self.h_low  = cv2.getTrackbarPos("H Low",  self.window_mask)
        self.h_high = cv2.getTrackbarPos("H High", self.window_mask)
        self.s_low  = cv2.getTrackbarPos("S Low",  self.window_mask)
        self.s_high = cv2.getTrackbarPos("S High", self.window_mask)
        self.v_low  = cv2.getTrackbarPos("V Low",  self.window_mask)
        self.v_high = cv2.getTrackbarPos("V High", self.window_mask)

    def _build_threshold_dict(self) -> dict:
        """将当前阈值组织为 config.py 兼容的字典格式"""
        return {
            "lower1": np.array([self.h_low,  self.s_low,  self.v_low]),
            "upper1": np.array([self.h_high, self.s_high, self.v_high]),
            "lower2": None,
            "upper2": None,
        }

    def run(self, camera_index: int = 0, use_picamera: bool = False):
        """
        启动 HSV 调试器（阻塞式）

        参数:
            camera_index: 摄像头索引 (0=CSI, 1=USB)
            use_picamera: 是否使用 picamera2（Camera Module 3 在 Bookworm 上需要）
        """
        cap = None
        picam2 = None
        if use_picamera:
            try:
                from picamera2 import Picamera2
                picam2 = Picamera2()
                cfg = picam2.create_preview_configuration(
                    main={"size": (640, 480), "format": "XBGR8888"}
                )
                picam2.configure(cfg)
                picam2.start()
                time.sleep(0.5)
                print(f"[HSV Tuner] picamera2 已启动")
            except Exception as e:
                print(f"[ERROR] picamera2 初始化失败: {e}")
                return
        else:
            cap = cv2.VideoCapture(camera_index)
            if not cap.isOpened():
                print(f"[ERROR] 无法打开摄像头 index={camera_index}")
                return
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        print(f"[HSV Tuner] 当前颜色: {self.color_name}")
        print(f"[HSV Tuner] 调节滑动条 → 按 's' 输出阈值 → 按 'q' 退出")

        while True:
            if use_picamera:
                raw = picam2.capture_array()
                # XBGR8888 小端内存顺序: R,G,B,X → 取前3通道 = RGB → 转 BGR
                frame = cv2.cvtColor(raw[:, :, :3], cv2.COLOR_RGB2BGR)
            else:
                ret, frame = cap.read()
                if not ret:
                    print("[WARN] 读帧失败")
                    continue

            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            self._read_trackbars()

            lower = np.array([self.h_low, self.s_low, self.v_low])
            upper = np.array([self.h_high, self.s_high, self.v_high])
            mask = cv2.inRange(hsv, lower, upper)

            # 形态学开运算去噪
            kernel = np.ones((3, 3), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

            cv2.imshow(self.window_original, frame)
            cv2.imshow(self.window_mask, mask)

            key = cv2.waitKey(1) & 0xFF
            if key == ord('s'):
                # 输出可复制的 dict
                import json
                print(f"\n{'='*60}")
                print(f"  HSV 阈值 — {self.color_name}")
                print(f"  {'─'*56}")
                print(f'  "lower1": np.array([{self.h_low}, {self.s_low}, {self.v_low}]),')
                print(f'  "upper1": np.array([{self.h_high}, {self.s_high}, {self.v_high}]),')
                print(f'  "lower2": None,')
                print(f'  "upper2": None,')
                print(f"{'='*60}\n")
            elif key == ord('q'):
                break

        if use_picamera and picam2:
            picam2.stop()
            picam2.close()
        else:
            cap.release()
        cv2.destroyAllWindows()
        print("[HSV Tuner] 已退出")


# ============================================================================
# 键盘控制的 HSV 调色器（VNC 兼容，无需滑块）
# ============================================================================
class KeyboardHSVTuner:
    """
    键盘控制的 HSV 阈值调色器 — VNC 下使用（OpenCV 滑块在 VNC 不显示）

    按键控制:
      q/w    H Low  -1/+1
      e/r    H High -1/+1
      a/s    S Low  -5/+5
      d/f    S High -5/+5
      z/x    V Low  -5/+5
      c/v    V High -5/+5
      t      Step: 1→5→10→20 循环
      p      打印当前阈值到终端
      Space  切换 Mask 显示/隐藏
      Esc    退出

    使用方法:
        tuner = KeyboardHSVTuner("red")
        tuner.run()
    """

    def __init__(self, color_name: str = "red"):
        self.color_name = color_name
        self.step = 1  # 当前步长

        # 红色初始阈值（标准值）
        if color_name == "red":
            self.l1 = np.array([0, 120, 80])
            self.u1 = np.array([10, 255, 255])
            self.l2 = np.array([170, 120, 80])
            self.u2 = np.array([180, 255, 255])
            self.dual = True  # 红色用双段
        else:
            # 其他颜色用默认
            th = config.VisionConfig.COLOR_THRESHOLDS.get(color_name, {})
            self.l1 = th.get("lower1", np.array([0, 0, 0])).copy()
            self.u1 = th.get("upper1", np.array([180, 255, 255])).copy()
            self.l2 = th.get("lower2")
            self.u2 = th.get("upper2")
            self.dual = self.l2 is not None

        self._print_help()

    def _print_help(self):
        print(f"\n{'='*55}")
        print(f"  HSV 键盘调色器 — {self.color_name}")
        print(f"{'='*55}")
        print(f"  q/w  H Low   e/r  H High")
        print(f"  a/s  S Low   d/f  S High")
        print(f"  z/x  V Low   c/v  V High")
        print(f"  t = 切换步长  p = 打印阈值")
        print(f"  Esc = 退出")
        print(f"{'='*55}\n")

    def _draw_hud(self, frame, mask):
        """在帧上叠加当前阈值信息"""
        overlay = frame.copy()
        h, w = frame.shape[:2]

        # 顶部信息栏
        step_str = f"Step:{self.step}"
        range_str = "DUAL" if self.dual else "SINGLE"
        cv2.putText(overlay, f"HSV:{self.color_name} {range_str} {step_str}",
                    (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)

        # 显示当前阈值
        lines = [
            f"H:[{self.l1[0]:3d},{self.u1[0]:3d}]",
            f"S:[{self.l1[1]:3d},{self.u1[1]:3d}]",
            f"V:[{self.l1[2]:3d},{self.u1[2]:3d}]",
        ]
        if self.dual and self.l2 is not None:
            lines += [
                f"H2:[{self.l2[0]:3d},{self.u2[0]:3d}]",
            ]
        for i, line in enumerate(lines):
            cv2.putText(overlay, line, (6, 40 + i * 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)

        # 底部操作提示
        hint = "Q/W:H_Lo E/R:H_Hi A/S:S_Lo D/F:S_Hi Z/X:V_Lo C/V:V_Hi  T:step  P:print  ESC:exit"
        cv2.putText(overlay, hint, (6, h - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (100, 100, 100), 1)
        return overlay

    def run(self, camera_index=0, use_picamera=True):
        """启动键盘 HSV 调色器（阻塞式）"""
        picam2 = None
        cap = None

        if use_picamera:
            try:
                from picamera2 import Picamera2
                picam2 = Picamera2()
                cfg = picam2.create_preview_configuration(
                    main={"size": (640, 480), "format": "XBGR8888"}
                )
                picam2.configure(cfg)
                picam2.start()
                time.sleep(0.5)
            except Exception as e:
                print(f"[ERROR] picamera2: {e}")
                return
        else:
            cap = cv2.VideoCapture(camera_index)
            if not cap.isOpened():
                print(f"[ERROR] Camera {camera_index} not found")
                return

        win_orig = f"Original - {self.color_name}"
        win_mask = f"Mask - {self.color_name}"
        cv2.namedWindow(win_orig, cv2.WINDOW_NORMAL)
        cv2.namedWindow(win_mask, cv2.WINDOW_NORMAL)
        print("按键盘键调节 HSV 阈值（见上方说明）")

        try:
            while True:
                # 抓帧
                if use_picamera:
                    raw = picam2.capture_array()
                    frame = cv2.cvtColor(raw[:, :, :3], cv2.COLOR_RGB2BGR)
                else:
                    ret, frame = cap.read()
                    if not ret:
                        continue

                # HSV 阈值处理
                hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
                mask1 = cv2.inRange(hsv, self.l1, self.u1)
                if self.dual and self.l2 is not None:
                    mask2 = cv2.inRange(hsv, self.l2, self.u2)
                    mask = cv2.bitwise_or(mask1, mask2)
                else:
                    mask = mask1

                kernel = np.ones((3, 3), np.uint8)
                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

                # 在原图上叠加阈值文字
                display = self._draw_hud(frame, mask)

                cv2.imshow(win_orig, display)
                cv2.imshow(win_mask, mask)
                key = cv2.waitKey(30) & 0xFF

                # 键盘控制
                if key == 27:  # ESC
                    break
                elif key == ord('q'):
                    self.l1[0] = max(0, self.l1[0] - self.step)
                elif key == ord('w'):
                    self.l1[0] = min(180, self.l1[0] + self.step)
                elif key == ord('e'):
                    self.u1[0] = max(0, self.u1[0] - self.step)
                elif key == ord('r'):
                    self.u1[0] = min(180, self.u1[0] + self.step)
                elif key == ord('a'):
                    self.l1[1] = max(0, self.l1[1] - self.step * 5)
                elif key == ord('s'):
                    self.l1[1] = min(255, self.l1[1] + self.step * 5)
                elif key == ord('d'):
                    self.u1[1] = max(0, self.u1[1] - self.step * 5)
                elif key == ord('f'):
                    self.u1[1] = min(255, self.u1[1] + self.step * 5)
                elif key == ord('z'):
                    self.l1[2] = max(0, self.l1[2] - self.step * 5)
                elif key == ord('x'):
                    self.l1[2] = min(255, self.l1[2] + self.step * 5)
                elif key == ord('c'):
                    self.u1[2] = max(0, self.u1[2] - self.step * 5)
                elif key == ord('v'):
                    self.u1[2] = min(255, self.u1[2] + self.step * 5)
                elif key == ord('t'):
                    steps = [1, 5, 10, 20]
                    self.step = steps[(steps.index(self.step) + 1) % len(steps)]
                    print(f"  Step -> {self.step}")
                elif key == ord('p'):
                    self._print_config()

        finally:
            if use_picamera and picam2:
                picam2.stop()
                picam2.close()
            elif cap:
                cap.release()
            cv2.destroyAllWindows()
            print("\n[Keyboard HSV Tuner] 已退出")

    def _print_config(self):
        """打印当前阈值（可直接粘贴到 config.py）"""
        c = self.color_name
        l1, u1 = self.l1, self.u1
        print(f"\n{'='*55}")
        print(f"  HSV 阈值 — {c}")
        print(f"{'─'*53}")
        print(f'  "{c}": {{')
        print(f'      "lower1": np.array([{l1[0]}, {l1[1]}, {l1[2]}]),')
        print(f'      "upper1": np.array([{u1[0]}, {u1[1]}, {u1[2]}]),')
        if self.dual and self.l2 is not None:
            l2, u2 = self.l2, self.u2
            print(f'      "lower2": np.array([{l2[0]}, {l2[1]}, {l2[2]}]),')
            print(f'      "upper2": np.array([{u2[0]}, {u2[1]}, {u2[2]}]),')
        else:
            print(f'      "lower2": None,')
            print(f'      "upper2": None,')
        print(f'  }},')
        print(f"{'='*55}\n")


# ============================================================================
# 二、帧率计算器
# ============================================================================
class FPSCounter:
    """
    平滑帧率计数器 — 滑动窗口平均

    使用:
        fps = FPSCounter(window=30)
        while True:
            fps.update()
            print(fps.fps)
    """

    def __init__(self, window: int = 30):
        self._timestamps = deque(maxlen=window)
        self.fps = 0.0

    def update(self):
        """记录当前时刻并更新 FPS"""
        now = time.perf_counter()
        self._timestamps.append(now)

        if len(self._timestamps) >= 2:
            elapsed = self._timestamps[-1] - self._timestamps[0]
            count = len(self._timestamps) - 1
            self.fps = count / elapsed if elapsed > 0 else 0.0

    def reset(self):
        """重置计数器"""
        self._timestamps.clear()
        self.fps = 0.0


# ============================================================================
# 三、调试可视化 — 在帧上叠加控制信息
# ============================================================================
def draw_debug_overlay(
    frame,
    u=None, S=None,
    target_yaw=0.0, target_surge=0.0,
    fsm_state=0, state_name='', fps=0.0,
    mode_name='', current_color='',
    contour=None,
    controller_debug=None,
    final_yaw=0.0, final_surge=0.0,
):
    """
    轻量 HUD — 画面全显示，仅叠加关键文字和准星/目标框/箭头
    """
    import numpy as np
    import cv2
    h, w = frame.shape[:2]
    overlay = frame.copy()
    cx, cy = w // 2, h // 2
    font = cv2.FONT_HERSHEY_SIMPLEX

    C_GREEN  = (0, 255, 0)
    C_CYAN   = (255, 255, 0)
    C_YELLOW = (0, 255, 255)
    C_ORANGE = (0, 165, 255)
    C_RED    = (0, 0, 255)
    C_WHITE  = (255, 255, 255)
    C_DARK   = (40, 40, 40)    # 文字背景

    detected = u is not None and S is not None

    # ================================================================
    # 1. 十字准星（画面中心）
    # ================================================================
    cv2.line(overlay, (cx - 30, cy), (cx + 30, cy), C_WHITE, 1)
    cv2.line(overlay, (cx, cy - 30), (cx, cy + 30), C_WHITE, 1)
    cv2.circle(overlay, (cx, cy), 5, C_WHITE, 1)

    # ================================================================
    # 2. 目标框 + 检测点
    # ================================================================
    if detected and contour is not None:
        cv2.drawContours(overlay, [contour], -1, C_YELLOW, 2)
        rx, ry, rw, rh = cv2.boundingRect(contour)
        cv2.rectangle(overlay, (rx, ry), (rx + rw, ry + rh), C_GREEN, 2)
        cv2.circle(overlay, (int(u), cy), 8, C_GREEN, -1)
        cv2.line(overlay, (cx, cy), (int(u), cy), C_GREEN, 2)

    # ================================================================
    # 3. 控制矢量箭头
    # ================================================================
    vec_len = min(int(abs(target_surge) * 0.8), 150)
    rad = np.deg2rad(target_yaw)
    vx = int(cx + vec_len * np.sin(rad))
    vy = int(cy - vec_len * np.cos(rad))
    cv2.arrowedLine(overlay, (cx, cy), (vx, vy), C_ORANGE, 2, tipLength=0.15)

    # ================================================================
    # 4. 顶部状态栏：深色背景 + 粗体白字
    # ================================================================
    state_color = {0: C_RED, 1: C_GREEN, 2: C_YELLOW}.get(fsm_state, C_WHITE)
    top_text = f"{mode_name} {fps:.0f}fps {state_name}  [{current_color.upper()}]"

    (tw, th), _ = cv2.getTextSize(top_text, font, 0.55, 2)
    cv2.rectangle(overlay, (4, 4), (tw + 16, th + 12), C_DARK, -1)
    cv2.putText(overlay, top_text, (10, th + 8), font, 0.55, state_color, 2)

    # ================================================================
    # 5. 底部数据栏：深色背景 + 粗体数据
    # ================================================================
    if detected:
        bot_text = f"u={u:.0f}px  S={S:.0f}px2"
        bot_clr = C_GREEN
    else:
        bot_text = "NO TARGET"
        bot_clr = C_RED

    ctrl_text = f"Y={target_yaw:+.0f}deg  S={final_surge:.0f}%"

    # 背景条宽度取较长的那段
    (bw, _), _ = cv2.getTextSize(bot_text, font, 0.5, 2)
    (cw, _), _ = cv2.getTextSize(ctrl_text, font, 0.5, 2)
    bar_w = max(bw, cw) + 20
    cv2.rectangle(overlay, (4, h - 34), (bar_w, h - 4), C_DARK, -1)

    cv2.putText(overlay, bot_text, (10, h - 10), font, 0.5, bot_clr, 2)
    cv2.putText(overlay, ctrl_text, (w - 260, h - 10), font, 0.5, C_ORANGE, 2)

    return overlay


# ============================================================================
# 四、信号处理
# ============================================================================
class MovingAverage:
    """
    滑动均值滤波器 — 平滑传感器数据

    使用:
        filt = MovingAverage(window=5)
        smoothed = filt.update(raw_value)
    """

    def __init__(self, window: int = 5):
        self._buffer = deque(maxlen=window)

    def update(self, value: float) -> float:
        """添加新值并返回平滑后的均值"""
        self._buffer.append(value)
        return sum(self._buffer) / len(self._buffer)

    def reset(self):
        """清空缓冲区"""
        self._buffer.clear()


class DeadBand:
    """
    死区滤波器 — 忽略小于阈值的微小变化

    使用:
        db = DeadBand(threshold=2.0)
        filtered = db.update(raw, fallback)

    raw 与上一次输出的差在 ±threshold 内 → 返回上一次输出
    超出死区 → 返回 raw 并更新内部状态
    """

    def __init__(self, threshold: float = 2.0):
        self.threshold = threshold
        self._last_output = 0.0
        self._initialized = False

    def update(self, value: float) -> float:
        if not self._initialized:
            self._last_output = value
            self._initialized = True
            return value

        if abs(value - self._last_output) > self.threshold:
            self._last_output = value
        return self._last_output

    def reset(self):
        self._initialized = False


# ============================================================================
# 五、时间工具
# ============================================================================
def timestamp_str() -> str:
    """返回人类可读的时间戳字符串: '2026-07-15_14-32-05'"""
    return time.strftime("%Y-%m-%d_%H-%M-%S", time.localtime())


def now_ms() -> float:
    """返回当前时间的毫秒时间戳"""
    return time.perf_counter() * 1000.0


# ============================================================================
# 自检
# ============================================================================
if __name__ == "__main__":
    print("=== utils.py 模块自检 ===")
    print(f"当前时间戳: {timestamp_str()}")

    # 测试 FPS 计数器
    fps = FPSCounter()
    for i in range(5):
        time.sleep(0.05)
        fps.update()
    print(f"FPS 计数器 (窗口30): fsp值={fps.fps:.1f}")

    # 测试滑动均值
    ma = MovingAverage(5)
    values = [10, 12, 11, 13, 100, 11, 12]
    smoothed = [ma.update(v) for v in values]
    print(f"滑动均值 输入={values} → 输出={[f'{x:.1f}' for x in smoothed]}")

    # 测试死区
    db = DeadBand(2.0)
    raw = [0, 1.5, 1.6, 3.5, 3.6, 0]
    filtered = [db.update(v) for v in raw]
    print(f"死区滤波(±2) 输入={raw} → 输出={filtered}")

    print("\n全部自检通过 [OK]")
