# -*- coding: utf-8 -*-
"""
=============================================================================
 perception.py — 第一层：感知层 (Perception Layer)
=============================================================================
 项目:   多模态仿生电鳐水下视觉巡航控制系统
 平台:   树莓派 4B (大脑) — Python 3.x
 职责:   从摄像头图像中提取目标的像素特征 (u, S)
         输入: 摄像头帧 (BGR numpy array) + 目标颜色 (str)
         输出: (u, S) 或 (None, None)

 设计原则: "极其单纯，不做任何判断"
   - 只输出两个像素数字: 横向坐标 u 和 像素面积 S
   - 不对"看到什么"做语义判断——那是 FSM 的工作
   - 三种模态共享完全相同的感知层（同样的相机、同样的水、同样的算法）
   - 返回 (None, None) 表示"这一帧什么都没有"
=============================================================================
"""

import cv2
import numpy as np
from typing import Tuple, Optional, List

import config


# ============================================================================
# 感知层主类
# ============================================================================
class PerceptionLayer:
    """
    视觉感知管线 — 单目相机 → HSV 目标检测 → (u, S)

    管线步骤:
      1. BGR → HSV 色域转换
      2. 颜色阈值二值化 (支持单段/双段 HSV 范围)
      3. 形态学开运算去噪
      4. 查找轮廓 → 选择最大轮廓
      5. 计算轮廓质心 (u) 和面积 (S)

    使用:
        perc = PerceptionLayer()
        perc.set_target("red")
        u, S = perc.detect(frame)

    返回:
        - (u, S)     : 检测成功，u=像素横坐标(px)，S=像素面积(px^2)
        - (None, None): 未检测到有效目标
    """

    def __init__(self):
        """初始化感知层"""
        self.cfg        = config.VisionConfig()
        self.cam_cfg    = config.CameraConfig()
        self.target_color: str = "red"
        self._hsv_thresholds: dict = {}

        # 形态学核（用于去噪）
        k = self.cfg.MORPH_KERNEL_SIZE
        self._morph_kernel = np.ones((k, k), np.uint8)

        # 高斯模糊核
        bs = self.cfg.BLUR_KERNEL_SIZE
        self._blur_ksize = (bs, bs)

        # 统计
        self.detect_count = 0     # 总检测帧数
        self.miss_count   = 0     # 总丢失帧数

    # ------------------------------------------------------------------
    def set_target(self, color: str):
        """
        切换当前追踪的目标颜色

        参数:
            color: 颜色名，如 "red", "green", "blue", "yellow"
                   必须在 config.VisionConfig.COLOR_THRESHOLDS 中存在

        副作用:
            - 更新 self.target_color
            - 预加载 HSV 阈值到 self._hsv_thresholds
        """
        if color not in self.cfg.COLOR_THRESHOLDS:
            raise ValueError(
                f"未知目标颜色 '{color}'，"
                f"可用值: {list(self.cfg.COLOR_THRESHOLDS.keys())}"
            )

        self.target_color = color
        self._hsv_thresholds = self.cfg.COLOR_THRESHOLDS[color]

    # ------------------------------------------------------------------
    def detect(self, frame: np.ndarray) -> Tuple[Optional[float], Optional[float]]:
        """
        从一帧图像中检测目标

        参数:
            frame: BGR 格式的摄像头帧 (H × W × 3, dtype=uint8)

        返回:
            (u, S)     : 目标横坐标(px) 和 面积(px^2)
            (None, None): 未检测到有效目标

        管线:
            RGB → HSV → 阈值二值化 → 形态学 → 轮廓 → 最大轮廓质心

        时间复杂度: 约 10-15ms @ 640×480 (树莓派 4B)
        """
        if frame is None:
            self.miss_count += 1
            return None, None

        # ---- Step 1: 高斯模糊去噪 ----
        blurred = cv2.GaussianBlur(frame, self._blur_ksize, 0)

        # ---- Step 2: BGR → HSV ----
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

        # ---- Step 3: 阈值二值化 ----
        # 支持单段或双段 HSV 范围（红色需要两段：0°~10° + 170°~180°）
        mask = None
        for key_prefix in ["", "2"]:
            lower_key = f"lower{key_prefix}1" if not key_prefix else f"lower2"
            upper_key = f"upper{key_prefix}1" if not key_prefix else f"upper2"

            lower = self._hsv_thresholds.get("lower1" if not key_prefix else "lower2")
            upper = self._hsv_thresholds.get("upper1" if not key_prefix else "upper2")

            # 跳过未定义的第二段
            if lower is None or upper is None:
                continue

            segment = cv2.inRange(hsv, lower, upper)
            if mask is None:
                mask = segment
            else:
                mask = cv2.bitwise_or(mask, segment)

        if mask is None:
            self.miss_count += 1
            return None, None

        # ---- Step 4: 形态学开运算（去除孤立噪点） ----
        if self.cfg.USE_MORPH_OPEN:
            mask = cv2.morphologyEx(
                mask, cv2.MORPH_OPEN, self._morph_kernel, iterations=1
            )

        # ---- Step 5: 查找轮廓 ----
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        if not contours:
            self.miss_count += 1
            return None, None

        # ---- Step 6: 选择最大轮廓 ----
        largest = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest)

        # 滤除噪点
        if area < self.cfg.MIN_VALID_AREA:
            self.miss_count += 1
            return None, None

        # ---- Step 7: 计算质心 ----
        M = cv2.moments(largest)
        if M["m00"] <= 0:
            self.miss_count += 1
            return None, None

        u = M["m10"] / M["m00"]   # 质心横坐标（px）
        # v = M["m01"] / M["m00"] # 质心纵坐标（暂不使用）

        self.detect_count += 1
        self._last_contour = largest   # 保存供 debug overlay 使用

        return float(u), area

    # ------------------------------------------------------------------
    @property
    def last_contour(self) -> Optional[np.ndarray]:
        """返回最近一次成功检测到的轮廓（供可视化使用）"""
        return getattr(self, '_last_contour', None)

    # ------------------------------------------------------------------
    @property
    def hit_rate(self) -> float:
        """检测命中率 = detect / (detect + miss)"""
        total = self.detect_count + self.miss_count
        if total == 0:
            return 1.0
        return self.detect_count / total

    # ------------------------------------------------------------------
    def reset_stats(self):
        """重置统计计数器"""
        self.detect_count = 0
        self.miss_count   = 0


# ============================================================================
# 简化的函数式接口（向后兼容）
# ============================================================================
def detect_target(frame: np.ndarray, color: str) -> Tuple[Optional[float], Optional[float]]:
    """
    函数式便捷接口 — 从单帧图像中检测指定颜色的目标

    参数:
        frame: BGR 图像
        color: 颜色名 ("red", "green", "blue", "yellow")

    返回:
        (u, S) 或 (None, None)
    """
    # 使用模块级缓存的检测器
    global _default_detector
    if '_default_detector' not in globals() or _default_detector is None:
        _default_detector = PerceptionLayer()

    _default_detector.set_target(color)
    return _default_detector.detect(frame)


# ============================================================================
# 自检
# ============================================================================
if __name__ == "__main__":
    print("=== perception.py 模块自检 ===")

    # 创建测试图像: 640×480 黑色背景上画一个绿色圆
    test_frame = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.circle(test_frame, (380, 240), 40, (0, 180, 0), -1)

    # 测试绿色检测
    perc = PerceptionLayer()
    perc.set_target("green")
    u, S = perc.detect(test_frame)

    print(f"测试图像: 640×480, 绿色圆心 (380, 240) 半径 40px")
    print(f"检测结果: u={u:.1f}px, S={S:.0f}px^2")
    print(f"期望: u≈380px, S≈5027px^2 (π×40^2)")

    if u is not None and S is not None:
        u_ok  = abs(u - 380) < 10
        S_ok  = abs(S - 5027) < 500
        if u_ok and S_ok:
            print("[OK] 检测结果符合预期")
        else:
            print(f"⚠ 偏差较大: Δu={u-380:.1f}, ΔS={S-5027:.0f}")
    else:
        print("✗ 检测失败！请检查 HSV 阈值")

    # 测试空帧
    test_blank = np.zeros((480, 640, 3), dtype=np.uint8)
    u2, S2 = perc.detect(test_blank)
    print(f"\n空白图像检测: ({u2}, {S2}) — 期望 (None, None)")
    print("[OK] 空帧处理正确" if (u2 is None and S2 is None) else "✗ 空帧处理有问题")
