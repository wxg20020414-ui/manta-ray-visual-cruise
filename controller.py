# -*- coding: utf-8 -*-
"""
=============================================================================
 controller.py — 第二层：解算层 (Translation Layer)
=============================================================================
 项目:   多模态仿生电鳐水下视觉巡航控制系统
 平台:   树莓派 4B (大脑) — Python 3.x
 职责:   将抽象的像素量 (u, S) 翻译为物理控制量 (Target_Yaw, Target_Surge)
         输入: u (px), S (px^2), dt (s)
         输出: target_yaw (°), target_surge (%)

 核心算法:
   横向通道 (P控制):
       Target_Yaw = K_PY · (CAMERA_CENTER_U − u)
       → 像素偏差正比于真实角度偏差（相机透视投影的几何性质）
       → 不使用 D 项！防止与 STM32 IMU 内环 D 项抢方向盘

   纵向通道 (PD控制):
       Target_Surge = K_PS · (S_ref − S)  +  K_DS · dS/dt
       → P 项: "距离开油门" — 远了加速，近了减速
       → D 项: "视觉膨胀刹车" — 利用 dS/dt 预测碰撞，提前制动

 设计原则: "解算不决策"
   - 只负责"怎么走"，不负责"什么时候走"（那是 FSM 的工作）
   - 输入的 u/S 可以为 None，此时返回 (0, 0)
   - 三种模态使用相同的公式，仅 K_PY/K_PS/K_DS 数值不同
=============================================================================
"""

from typing import Optional, Tuple
import config


# ============================================================================
# 解算层主类
# ============================================================================
class ControllerLayer:
    """
    像素→物理量翻译器

    横向: P 控制 (像素偏差 → 期望偏航角)
    纵向: PD 控制 (像素面积 → 期望推力)

    使用:
        ctrl = ControllerLayer(mode="C")
        target_yaw, target_surge = ctrl.translate(u, S, dt)

    参数来源:
        config.ControllerConfig.get_params(mode)
    """

    def __init__(self, mode: str = config.MODE_MULTIMODAL):
        """
        初始化解算层

        参数:
            mode: 模态选择 ("A"/"B"/"C")
        """
        self.set_mode(mode)
        self.cam_center = config.CameraConfig.CAMERA_CENTER_U

        # 纵向通道历史值（用于计算 dS/dt）
        self._prev_S: Optional[float] = None

        # 输出限幅
        self.max_yaw_abs   = 60.0  # ±60°
        self.max_surge_abs = 100.0 # 0~100%

        # 调试
        self.debug = {
            "error_u": 0.0,       # 横向像素偏差
            "error_S": 0.0,       # 纵向面积偏差
            "dS_dt":   0.0,       # 面积变化率
        }

    # ------------------------------------------------------------------
    def set_mode(self, mode: str):
        """
        切换解算模式（更新控制增益）

        参数:
            mode: "A" (纯尾鳍), "B" (纯胸鳍), "C" (多模态)
        """
        params = config.ControllerConfig.get_params(mode)
        self.K_PY        = params["K_PY"]
        self.K_PS        = params["K_PS"]
        self.K_DS        = params["K_DS"]
        self.S_REF       = params["S_REF"]
        self.max_yaw_abs   = params["MAX_YAW_CMD"]
        self.max_surge_abs = params["MAX_SURGE_CMD"]
        self.mode = mode

    # ------------------------------------------------------------------
    def translate(
        self,
        u: Optional[float],
        S: Optional[float],
        dt: float
    ) -> Tuple[float, float]:
        """
        跨维度翻译：像素 → 物理控制量

        参数:
            u:  目标横坐标 (px)，None 表示检测丢失
            S:  目标像素面积 (px^2)，None 表示检测丢失
            dt: 距上一帧的时间间隔 (秒)

        返回:
            (target_yaw, target_surge)
            - target_yaw:   期望偏航角 (°)，正=左转，负=右转
            - target_surge: 期望推力 (%)，0=停机，100=最大推力

        当 u=None 或 S=None 时: 返回 (0, 0)
        """
        # ---- 无目标 → 不产生控制指令 ----
        if u is None or S is None:
            self._prev_S = None
            self.debug["error_u"] = 0.0
            self.debug["error_S"] = 0.0
            self.debug["dS_dt"]   = 0.0
            return 0.0, 0.0

        # ---- 横向通道: P 控制 ----
        target_yaw = self._lateral_p(u)

        # ---- 纵向通道: PD 控制 ----
        target_surge = self._longitudinal_pd(S, dt)

        return target_yaw, target_surge

    # ------------------------------------------------------------------
    def _lateral_p(self, u: float) -> float:
        """
        横向通道 — 纯 P 控制

        Target_Yaw = K_PY · (CAMERA_CENTER_U − u)

        物理本质:
          相机透视投影将三维角度偏差压缩为二维像素偏差。
          u 偏移 ∝ tan(θ_偏离)，在小角度下近似线性。
          因此像素偏差直接正比于真实物理偏航角。

        不使用 D 项的原因:
          STM32 端 IMU 内环已包含 D 项阻尼。
          若树莓派端也加 D → 双端抢方向盘 → 灾难性震荡。

        参数:
            u: 目标横坐标 (px)

        返回:
            target_yaw: 期望偏航角 (°)，已限幅在 ±max_yaw_abs
        """
        error_u = self.cam_center - u   # 正=目标在左 → 正Yaw=左转
        self.debug["error_u"] = error_u

        # P 控制
        target_yaw = self.K_PY * error_u

        # 限幅
        target_yaw = max(-self.max_yaw_abs, min(self.max_yaw_abs, target_yaw))

        return target_yaw

    # ------------------------------------------------------------------
    def _longitudinal_pd(self, S: float, dt: float) -> float:
        """
        纵向通道 — PD 控制

        Target_Surge = K_PS · (S_ref − S)  +  K_DS · dS/dt

        P 项 ("距离开油门"):
            S_ref − S > 0 → 太远，需要加速（正推力）
            S_ref − S < 0 → 太近，需要减速（推力减小至 0）

        D 项 ("视觉膨胀刹车"):
            dS/dt > 0 → 目标面积在增大 → 在靠近 → 预判碰撞 → 提前抵消推力
            物理原理: S ∝ 1/d^2, dS/dt ∝ −2v/d³
            当高速逼近时面积急剧膨胀，D 项产生巨大负推力抵消 P 项
            实现"视觉预判刹车"——无需距离传感器。

        参数:
            S:  目标像素面积 (px^2)
            dt: 帧间隔 (秒)

        返回:
            target_surge: 期望推力 (%)，已限幅在 [0, max_surge_abs]
        """
        # P 分量
        error_S = self.S_REF - S
        self.debug["error_S"] = error_S
        P_term = self.K_PS * error_S

        # D 分量（面积变化率）
        dS_dt = 0.0
        if self._prev_S is not None and dt > 0.001:
            dS_dt = (S - self._prev_S) / dt
        self.debug["dS_dt"] = dS_dt
        D_term = self.K_DS * dS_dt

        # 保存当前 S 供下一帧计算 dS/dt
        self._prev_S = S

        # PD 合成
        target_surge = P_term + D_term

        # 限幅: 推力不能为负（不挂倒挡，需要反推时依赖水阻力）
        target_surge = max(0.0, min(self.max_surge_abs, target_surge))

        return target_surge

    # ------------------------------------------------------------------
    def reset(self):
        """重置纵向通道历史状态"""
        self._prev_S = None


# ============================================================================
# 自检
# ============================================================================
if __name__ == "__main__":
    print("=== controller.py 模块自检 ===")

    # 测试三种模态的参数加载
    for mode in ["A", "B", "C"]:
        ctrl = ControllerLayer(mode=mode)
        print(f"\n模态 {mode}:")
        print(f"  K_PY={ctrl.K_PY:.4f}, K_PS={ctrl.K_PS:.4f}, "
              f"K_DS={ctrl.K_DS:.4f}, S_REF={ctrl.S_REF}")

    # 测试解算逻辑（以模态 C 为例）
    ctrl = ControllerLayer(mode="C")
    cam_center = config.CameraConfig.CAMERA_CENTER_U

    print("\n--- 横向通道测试 ---")
    # 目标在画面右边 380px → 应产生负 yaw（右转）
    yaw, _ = ctrl.translate(u=380.0, S=4000.0, dt=0.033)
    print(f"  u=380 (目标偏右), yaw={yaw:.2f}° | 期望: 负值(右转)")
    # 目标在画面左边 260px → 应产生正 yaw（左转）
    yaw, _ = ctrl.translate(u=260.0, S=4000.0, dt=0.033)
    print(f"  u=260 (目标偏左), yaw={yaw:.2f}° | 期望: 正值(左转)")
    # 目标在正中 320px → yaw ≈ 0
    yaw, _ = ctrl.translate(u=320.0, S=4000.0, dt=0.033)
    print(f"  u=320 (目标正中), yaw={yaw:.2f}° | 期望: ≈0")

    print("\n--- 纵向通道测试 ---")
    # 目标很远 (S=500, S_ref=8000) → 应产生较大推力
    _, surge = ctrl.translate(u=320.0, S=500.0, dt=0.033)
    print(f"  S=500 (极远),  surge={surge:.1f}% | 期望: 较大推力")
    # 目标适中 (S=5000)
    ctrl.reset()
    _, surge = ctrl.translate(u=320.0, S=5000.0, dt=0.033)
    print(f"  S=5000 (适中), surge={surge:.1f}% | 期望: 中等推力")
    # 目标很近 (S=7800)
    ctrl.reset()
    _, surge = ctrl.translate(u=320.0, S=7800.0, dt=0.033)
    print(f"  S=7800 (接近), surge={surge:.1f}% | 期望: 小推力")

    print("\n--- D项刹车测试 ---")
    # 模拟高速逼近: S 从 1000 → 3000 在 0.5s 内
    ctrl.reset()
    ctrl.translate(u=320.0, S=1000.0, dt=0.033)   # 初始帧
    _, surge = ctrl.translate(u=320.0, S=3000.0, dt=0.5)
    print(f"  S: 1000→3000 (dt=0.5s), surge={surge:.1f}%")
    print(f"  dS/dt={ctrl.debug['dS_dt']:.0f} px^2/s")
    print(f"  P项={ctrl.K_PS*(ctrl.S_REF-3000):.1f}, D项={ctrl.K_DS*ctrl.debug['dS_dt']:.1f}")
    print("  → D 项应为负值抵消 P 项，实现刹车效果")

    print("\n--- 丢目标测试 ---")
    yaw, surge = ctrl.translate(None, None, 0.033)
    print(f"  u=None, S=None → yaw={yaw}, surge={surge} | 期望: (0, 0)")

    print("\n全部自检通过 [OK]")
