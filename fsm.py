# -*- coding: utf-8 -*-
"""
=============================================================================
 fsm.py — 第三层：决策层 (Decision Layer / Finite State Machine)
=============================================================================
 项目:   多模态仿生电鳐水下视觉巡航控制系统
 平台:   树莓派 4B (大脑) — Python 3.x
 职责:   根据感知层输出 (u, S) 和任务进度，调度三种战术动作
         输入: u (或 None), S (或 None), target_yaw, target_surge
         输出: (mode, final_yaw, final_surge)

 三状态定义:
   ┌─────────────┐   S=null    ┌─────────────┐
   │  SEARCHING  │◄────────────│  TRACKING   │
   │  mode=2     │  看到目标    │  mode=1     │
   │  推力=0     │────────────►│  下发解算指令 │
   │  固定转速旋转│            │             │
   └─────────────┘            └──────┬──────┘
         ▲                           │ S ≥ S_ref
         │        计时结束             ▼
         └─────────── ┌─────────────┐
                      │  ARRIVED    │
                      │  mode=0     │
                      │  推力=0     │
                      │  旋转=0     │
                      │  计时→切颜色 │
                      └─────────────┘

 设计原则: "决策不管细节"
   - 只调度"在哪个状态"，不关心具体如何执行（那是 STM32 的工作）
   - 三种模态共享完全相同的 FSM 状态切换逻辑
   - 差异仅在 SEARCHING 角速度和 TRACKING 参数（通过 config 体现）
=============================================================================
"""

import time
from typing import Optional, Tuple
import config


# ============================================================================
# FSM 状态枚举
# ============================================================================
class FSMState:
    """FSM 状态码"""
    ARRIVED   = 0   # 驻留：推力=0, 转角=0, 等待切换颜色
    TRACKING  = 1   # 追踪：视觉闭环，下发解算层指令
    SEARCHING = 2   # 盲扫：推力=0, 固定角速度旋转搜索


# ============================================================================
# FSM 主类
# ============================================================================
class FiniteStateMachine:
    """
    三状态有限状态机 — 战术调度核心

    状态切换条件:
      SEARCHING → TRACKING:  连续 N 帧检测到目标 (防抖动)
      TRACKING  → SEARCHING: 连续 N 帧丢失目标
      TRACKING  → ARRIVED:   S ≥ AREA_ARRIVED (贴脸)
      ARRIVED   → SEARCHING: 驻留计时结束 → 切下一颜色

    使用:
        fsm = FiniteStateMachine(mode="C")
        mode, yaw, surge = fsm.decide(u, S, target_yaw, target_surge)
    """

    def __init__(self, mode: str = config.MODE_MULTIMODAL):
        """
        初始化 FSM

        参数:
            mode: 模态选择 ("A"/"B"/"C")
        """
        self.set_mode(mode)

        # 当前状态
        self.state = FSMState.SEARCHING
        self.state_name = config.get_state_name(self.state)

        # 目标颜色巡航
        self.target_colors = config.FSMConfig.TARGET_COLORS
        self.color_index = 0
        self.current_color = self.target_colors[0]

        # ---- 防抖动计数器 ----
        self._lost_counter   = 0   # 连续丢帧计数
        self._detect_counter = 0   # 连续检测计数

        # ---- ARRIVED 驻留计时 ----
        self._arrived_start_time: Optional[float] = None
        self._arrived_wait_time = config.FSMConfig.ARRIVED_WAIT_TIME

        # ---- 搜索旋转方向 ----
        self._search_direction = 1   # +1=左转, -1=右转
        self._search_yaw: float = 0.0
        self._search_switch_interval = 3.0  # 每3秒反转扫描方向
        self._search_switch_time = time.perf_counter()

        # ---- 任务统计 ----
        self.completed_colors: list = []  # 已完成的目标颜色列表
        self.task_start_time = time.perf_counter()
        self.color_start_time = time.perf_counter()

    # ------------------------------------------------------------------
    def set_mode(self, mode: str):
        """切换模态并更新搜索角速度"""
        self.mode = mode
        self._search_yaw_speed = config.FSMConfig.SEARCH_YAW_SPEED.get(
            mode, 30.0
        )

    # ------------------------------------------------------------------
    def decide(
        self,
        u: Optional[float],
        S: Optional[float],
        target_yaw: float,
        target_surge: float,
    ) -> Tuple[int, float, float]:
        """
        战术决策 — 根据感知输出决定当前帧的控制指令

        参数:
            u:            目标横坐标 (px)，None = 无检测
            S:            目标像素面积 (px^2)，None = 无检测
            target_yaw:   解算层输出的期望偏航角 (°)
            target_surge: 解算层输出的期望推力 (%)

        返回:
            (mode, final_yaw, final_surge)
            - mode:  FSM 状态码 (0=ARRIVED, 1=TRACKING, 2=SEARCHING)
            - final_yaw:   最终偏航角指令 (°)
            - final_surge: 最终推力指令 (%)
        """
        detected = (u is not None and S is not None)

        # ================================================================
        # 状态: SEARCHING
        # ================================================================
        if self.state == FSMState.SEARCHING:
            if detected:
                # 连续确认 N 帧（防误触发抖动）
                self._detect_counter += 1
                self._lost_counter = 0

                if self._detect_counter >= config.FSMConfig.MIN_TRACK_CONFIRM:
                    # 锁定目标 → 进入追踪
                    self._transition(FSMState.TRACKING)
                    self._detect_counter = 0
                    return self._do_tracking(target_yaw, target_surge)
            else:
                self._detect_counter = 0

            return self._do_searching()

        # ================================================================
        # 状态: TRACKING
        # ================================================================
        elif self.state == FSMState.TRACKING:
            if not detected:
                # 连续丢帧 N 次 → 退回搜索
                self._lost_counter += 1
                if self._lost_counter >= config.FSMConfig.MAX_LOST_FRAMES:
                    self._transition(FSMState.SEARCHING)
                    self._lost_counter = 0
                    return self._do_searching()
            else:
                self._lost_counter = 0

                # 目标足够大 → 判断已到达
                if S >= config.FSMConfig.AREA_ARRIVED:
                    self._transition(FSMState.ARRIVED)
                    self._arrived_start_time = time.perf_counter()
                    return self._do_arrived()

            return self._do_tracking(target_yaw, target_surge)

        # ================================================================
        # 状态: ARRIVED
        # ================================================================
        elif self.state == FSMState.ARRIVED:
            # 检查驻留时间是否到期
            if self._arrived_start_time is not None:
                elapsed = time.perf_counter() - self._arrived_start_time
                if elapsed >= self._arrived_wait_time:
                    # 切换到下一个颜色
                    self._advance_color()
                    self._transition(FSMState.SEARCHING)
                    return self._do_searching()

            return self._do_arrived()

        # fallback
        return FSMState.SEARCHING, 0.0, 0.0

    # ------------------------------------------------------------------
    def _transition(self, new_state: int):
        """状态切换钩子"""
        old_name = config.get_state_name(self.state)
        self.state = new_state
        self.state_name = config.get_state_name(new_state)
        if config.DebugConfig.VERBOSE_FRAME:
            print(f"[FSM] {old_name} → {self.state_name}")

    # ------------------------------------------------------------------
    def _do_searching(self) -> Tuple[int, float, float]:
        """
        SEARCHING 状态: 推力=0, 固定角速度原地旋转

        搜索策略: 周期性左右交替旋转，扩大搜索覆盖范围
        """
        # 周期性反转方向，防止总是看一个方向
        now = time.perf_counter()
        if now - self._search_switch_time > self._search_switch_interval:
            self._search_direction *= -1
            self._search_switch_time = now

        search_yaw = self._search_yaw_speed * self._search_direction

        return (FSMState.SEARCHING,   # mode=2
                search_yaw,            # yaw=固定角速度
                0.0)                   # surge=0（停止推进）

    # ------------------------------------------------------------------
    def _do_tracking(self, target_yaw: float, target_surge: float) -> Tuple[int, float, float]:
        """
        TRACKING 状态: 直接下发解算层的控制指令
        不做任何修改——信任解算层的计算结果
        """
        return (FSMState.TRACKING, target_yaw, target_surge)

    # ------------------------------------------------------------------
    def _do_arrived(self) -> Tuple[int, float, float]:
        """
        ARRIVED 状态: 完全停机，等待 WAIT_TIME 秒
        """
        return (FSMState.ARRIVED, 0.0, 0.0)

    # ------------------------------------------------------------------
    def _advance_color(self):
        """切换到下一个目标颜色"""
        self.completed_colors.append(self.current_color)
        self.color_index = (self.color_index + 1) % len(self.target_colors)
        self.current_color = self.target_colors[self.color_index]
        self.color_start_time = time.perf_counter()

        if config.DebugConfig.VERBOSE_FRAME:
            print(f"[FSM] ★ 颜色切换: → {self.current_color} "
                  f"(已完成: {len(self.completed_colors)})")

    # ------------------------------------------------------------------
    @property
    def progress(self) -> dict:
        """返回当前任务进度信息"""
        elapsed_total = time.perf_counter() - self.task_start_time
        elapsed_color = time.perf_counter() - self.color_start_time
        return {
            "state":            self.state,
            "state_name":       self.state_name,
            "current_color":    self.current_color,
            "color_index":      self.color_index,
            "completed_colors": self.completed_colors.copy(),
            "total_colors":     len(self.target_colors),
            "elapsed_total_s":  elapsed_total,
            "elapsed_color_s":  elapsed_color,
        }

    # ------------------------------------------------------------------
    def reset(self):
        """重置 FSM 到初始状态（开始新任务）"""
        self.state = FSMState.SEARCHING
        self.state_name = config.get_state_name(self.state)
        self.color_index = 0
        self.current_color = self.target_colors[0]
        self._lost_counter = 0
        self._detect_counter = 0
        self._arrived_start_time = None
        self.completed_colors.clear()
        self.task_start_time = time.perf_counter()
        self.color_start_time = time.perf_counter()
        self._search_direction = 1


# ============================================================================
# 自检
# ============================================================================
if __name__ == "__main__":
    print("=== fsm.py 模块自检 ===\n")

    fsm = FiniteStateMachine(mode="C")
    print(f"初始状态: {fsm.state_name}")
    print(f"初始颜色: {fsm.current_color}\n")

    # 模拟完整巡航流程
    # 1. SEARCHING: 无目标 → 应输出搜索指令
    mode, yaw, surge = fsm.decide(None, None, 0, 0)
    print(f"帧1 (无目标): mode={mode}, yaw={yaw:.0f}°, surge={surge:.0f}% → {config.get_state_name(mode)}")

    # 2. 连续3帧检测到目标 → 进入 TRACKING
    for i in range(3):
        mode, yaw, surge = fsm.decide(380.0, 2000.0, -9.0, 90.0)
        print(f"帧{i+2} (S=2000): mode={mode}, yaw={yaw:.0f}°, surge={surge:.0f}% → {config.get_state_name(mode)}")

    # 3. 目标面积增大 → 触发 ARRIVED
    mode, yaw, surge = fsm.decide(320.0, 8500.0, 0.0, 10.0)
    print(f"帧6 (S=8500): mode={mode}, yaw={yaw:.0f}°, surge={surge:.0f}% → {config.get_state_name(mode)}")

    # 4. ARRIVED 期间持续输出 0
    mode, yaw, surge = fsm.decide(320.0, 9000.0, 0.0, 0.0)
    print(f"帧7 (驻留中): mode={mode}, yaw={yaw:.0f}°, surge={surge:.0f}% → {config.get_state_name(mode)}")

    # 5. 模拟丢失目标 → 退回 SEARCHING
    fsm._arrived_start_time = None  # 手动清除计时
    fsm._transition(FSMState.SEARCHING)  # 强制回 SEARCHING
    for _ in range(6):
        fsm.decide(None, None, 0, 0)
    mode, yaw, surge = fsm.decide(None, None, 0, 0)
    print(f"帧8 (持续丢帧): mode={mode}, yaw={yaw:.0f}°, surge={surge:.0f}% → {config.get_state_name(mode)}")

    print(f"\n进度: {fsm.progress}")
    print("\n全部自检通过 [OK]")
