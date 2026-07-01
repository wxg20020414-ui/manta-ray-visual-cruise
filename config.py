# -*- coding: utf-8 -*-
"""
=============================================================================
 config.py — 全局配置参数文件
=============================================================================
 项目:  多模态仿生电鳐水下视觉巡航控制系统
 平台:  树莓派 4B (大脑) — Python 3.x
 功能:  所有可调参数集中管理，仅修改此文件即可切换三种模态

 设计原则:
   - "所有参数浮在表面，所有逻辑藏在底层"
   - 三种模态（A/B/C）共享完全相同的代码框架
   - 实验公平性：模态类型是唯一的自变量
   - 每类参数都有物理含义注释和标定方法说明

 参数集:
   Group A (MODE_CAUDAL)     — 纯尾鳍推进
   Group B (MODE_PECTORAL)   — 纯胸鳍推进
   Group C (MODE_MULTIMODAL) — 多模态协同
=============================================================================
"""

import numpy as np

# ============================================================================
# 一、模态选择（实验时仅修改此变量）
# ============================================================================
MODE_CAUDAL    = "A"   # 纯尾鳍推进
MODE_PECTORAL  = "B"   # 纯胸鳍推进
MODE_MULTIMODAL = "C"  # 多模态协同

# ★ 当前激活的模态 — 实验时修改这里即可 ★
CURRENT_MODE = MODE_MULTIMODAL


# ============================================================================
# 二、相机参数
# ============================================================================
class CameraConfig:
    """摄像头硬件参数 — 三种模态完全相同"""
    # 分辨率（px）
    FRAME_WIDTH  = 640
    FRAME_HEIGHT = 480

    # 画面中心横坐标 = FRAME_WIDTH / 2
    CAMERA_CENTER_U = FRAME_WIDTH // 2   # 320

    # 相机索引（0=内置CSI摄像头, 1=USB外接）
    CAMERA_INDEX = 0

    # 摄像头焦距（mm）— 仅用于文档记录，不参与计算
    # K_py 本质上就是 1/f_x 的工程近似值
    FOCAL_LENGTH_MM = 3.6


# ============================================================================
# 三、视觉感知参数 — 三种模态完全相同
# ============================================================================
class VisionConfig:
    """视觉感知层参数 — 同样的相机、同样的水、同样的目标"""

    # ---- 颜色阈值 (HSV) ----
    # 水下环境需要实测标定，此处为预估值
    # 标定方法: 运行 utils.hsv_tuner() 在水下对每种颜色实测
    COLOR_THRESHOLDS = {
        "red": {
            # 红色在HSV色轮两端: [0°~10°] 和 [170°~180°]
            "lower1": np.array([0,  120, 80]),
            "upper1": np.array([10, 255, 255]),
            "lower2": np.array([170, 120, 80]),
            "upper2": np.array([180, 255, 255]),
        },
        "green": {
            "lower1": np.array([50,  100, 60]),
            "upper1": np.array([85,  255, 255]),
            "lower2": None,   # 绿色不需要第二段
            "upper2": None,
        },
        "blue": {
            "lower1": np.array([95,  120, 80]),
            "upper1": np.array([130, 255, 255]),
            "lower2": None,
            "upper2": None,
        },
        "yellow": {
            "lower1": np.array([22,  100, 100]),
            "upper1": np.array([38,  255, 255]),
            "lower2": None,
            "upper2": None,
        },
    }

    # 最小有效目标面积（px^2）— 低于此值视为噪点
    # 标定方法: 最远距离 3m 处各颜色的像素面积，取 max(50, S_3m)
    MIN_VALID_AREA = 50

    # 形态学操作核大小
    MORPH_KERNEL_SIZE = 3

    # 是否开启形态学开运算（去噪）
    USE_MORPH_OPEN = True

    # 高斯模糊核大小（必须为奇数）
    BLUR_KERNEL_SIZE = 5


# ============================================================================
# 四、解算层（Controller）参数 — 三种模态的核心差异
# ============================================================================
class ControllerConfig:
    """
    解算层参数集 — 三种模态数值不同但公式完全相同

    横向通道: Target_Yaw = K_PY * (CAMERA_CENTER_U - u)
    纵向通道: Target_Surge = K_PS * (S_ref - S) + K_DS * dS/dt

    标定方法（水下盲调法）:
      K_PY: 鱼转弯太慢/欠阻尼 → 调大；鱼左右摇头/过阻尼 → 调小
      K_PS: 远距离加速太慢 → 调大；近距离停车太快冲不到 → 调小
      K_DS: 刹车太猛没冲到 → 调小；刹车不够撞墙 → 调大
    """

    # ---- Mode A: 纯尾鳍 ----
    # 尾鳍偏置力矩弱 → 降 K_PY 增益防超调
    # 尾鳍推力强 → 小 K_PS 即可
    # 尾鳍惯性大 → 大 K_DS 提前刹车
    MODE_A = {
        "K_PY":        0.10,    # °/px — 横向P增益（低：尾鳍转向力矩弱）
        "MAX_YAW_CMD": 60.0,    # °   — 安全限幅
        "K_PS":        0.010,   # %/px^2 — 纵向P增益（低：尾鳍推力强）
        "K_DS":        0.008,   # %/(px^2/s) — 纵向D增益（高：尾鳍惯性大需提前刹车）
        "MAX_SURGE_CMD": 100.0, # %   — 推力上限
        "S_REF":       8000,    # px^2 — 目标参考面积（~20cm物理距离）
    }

    # ---- Mode B: 纯胸鳍 ----
    # 胸鳍差动响应快 → 可用更高 K_PY
    # 胸鳍推力弱 → 需更大 K_PS 补偿
    # 胸鳍可反推制动，惯性小 → 小 K_DS 即可
    MODE_B = {
        "K_PY":        0.20,    # °/px — 横向P增益（高：胸鳍差动快）
        "MAX_YAW_CMD": 60.0,
        "K_PS":        0.020,   # %/px^2 — 纵向P增益（高：胸鳍推力弱需补偿）
        "K_DS":        0.002,   # %/(px^2/s) — 纵向D增益（低：胸鳍可反推制动）
        "MAX_SURGE_CMD": 100.0,
        "S_REF":       8000,
    }

    # ---- Mode C: 多模态协同 ----
    # 直道用尾鳍（同A），转弯用胸鳍（同B）→ 折中参数
    # K_PY 取B的值（转弯时胸鳍接管）
    # K_PS 取中间值
    # K_DS 取中间值（末端胸鳍辅助制动）
    MODE_C = {
        "K_PY":        0.15,
        "MAX_YAW_CMD": 60.0,
        "K_PS":        0.015,
        "K_DS":        0.005,
        "MAX_SURGE_CMD": 100.0,
        "S_REF":       8000,
    }

    @classmethod
    def get_params(cls, mode: str) -> dict:
        """根据模态返回对应的解算层参数"""
        mapping = {
            MODE_CAUDAL:    cls.MODE_A,
            MODE_PECTORAL:  cls.MODE_B,
            MODE_MULTIMODAL: cls.MODE_C,
        }
        return mapping.get(mode, cls.MODE_C)


# ============================================================================
# 五、FSM 状态机参数
# ============================================================================
class FSMConfig:
    """有限状态机参数"""

    # 到达阈值 — 当 S ≥ AREA_ARRIVED 时判定为 ARRIVED
    # 注意: 必须大于 S_REF，防止追踪阶段误触发
    AREA_ARRIVED = 20000  # px^2（远大于 S_REF=8000）

    # 搜索旋转速度（°/s）— 盲扫阶段的期望偏航角速度
    # A: 尾鳍偏置慢转（15°/s，转弯力矩弱）
    # B: 胸鳍CPG快转（30°/s，零半径全覆盖）
    # C: 尾鳍停机+胸鳍快转（同B）
    SEARCH_YAW_SPEED = {
        MODE_CAUDAL:    15.0,
        MODE_PECTORAL:  30.0,
        MODE_MULTIMODAL: 30.0,
    }

    # ARRIVED 状态驻留时间（秒）
    ARRIVED_WAIT_TIME = 3.0

    # 目标颜色序列（按巡航顺序）
    TARGET_COLORS = ["red", "green", "blue", "yellow"]

    # 最大连续丢帧数 — 超过此值才切换 SEARCHING（防抖动）
    MAX_LOST_FRAMES = 5

    # TRACKING 中检测到目标的最小连续帧数
    MIN_TRACK_CONFIRM = 3


# ============================================================================
# 六、主循环参数
# ============================================================================
class LoopConfig:
    """主循环控制参数"""

    # 目标帧率（Hz）— 树莓派 4B 推荐 30Hz
    FPS_TARGET = 30.0
    FRAME_PERIOD_MS = 1000.0 / FPS_TARGET   # ~33.3 ms

    # 串口配置
    UART_PORT      = "/dev/ttyAMA0"  # 树莓派硬件串口
    UART_BAUDRATE  = 115200
    UART_TIMEOUT   = 0.01            # 10ms 超时（不阻塞）

    # 是否显示调试窗口
    SHOW_DEBUG_WINDOW = True

    # 是否在调试窗口中绘制控制信息
    DRAW_OVERLAY = True

    # 日志文件输出路径
    LOG_DIR = "./logs"


# ============================================================================
# 七、校准与调试开关
# ============================================================================
class DebugConfig:
    """调试和标定开关 — 正式实验时全部置 False"""

    # 是否打印每帧的详细控制信息到终端
    VERBOSE_FRAME = False

    # 是否显示 HSV 滑块调试窗口
    # 开启后会阻塞主循环，仅用于标定阶段
    HSV_TUNER_MODE = False

    # 是否记录所有原始帧到磁盘（会占用大量空间）
    SAVE_RAW_FRAMES = False

    # 模拟模式：不使用真实摄像头，而是回放视频文件
    SIMULATION_MODE = False
    SIMULATION_VIDEO_PATH = "./test_video.mp4"

    # 模拟模式：不使用真实串口，打印到终端
    UART_MOCK_MODE = False


# ============================================================================
# 八、便捷访问函数
# ============================================================================
def get_mode_name(mode: str) -> str:
    """返回模态的中文名称"""
    names = {
        MODE_CAUDAL:    "纯尾鳍推进 (Caudal-Fin Only)",
        MODE_PECTORAL:  "纯胸鳍推进 (Pectoral-Fin Only)",
        MODE_MULTIMODAL: "多模态协同 (Multimodal Synergy)",
    }
    return names.get(mode, "Unknown")


def get_state_name(state: int) -> str:
    """返回FSM状态的中文名称"""
    names = {
        0: "ARRIVED   (驻留)",
        1: "TRACKING  (追踪)",
        2: "SEARCHING (盲扫)",
    }
    return names.get(state, f"UNKNOWN({state})")


def print_config_summary():
    """打印当前配置摘要 — 每次启动时调用"""
    mode = CURRENT_MODE
    params = ControllerConfig.get_params(mode)
    fsm_speed = FSMConfig.SEARCH_YAW_SPEED.get(mode, 30.0)

    print("=" * 62)
    print(f"  多模态仿生电鳐 — 水下视觉巡航控制系统")
    print(f"  当前模态: {get_mode_name(mode)}")
    print(f"  {'─' * 56}")
    print(f"  相机分辨率:  {CameraConfig.FRAME_WIDTH}×{CameraConfig.FRAME_HEIGHT}")
    print(f"  目标帧率:    {LoopConfig.FPS_TARGET} Hz")
    print(f"  解算层 K_PY:  {params['K_PY']:.3f} °/px")
    print(f"  解算层 K_PS:  {params['K_PS']:.4f} %/px^2")
    print(f"  解算层 K_DS:  {params['K_DS']:.4f} %/(px^2/s)")
    print(f"  解算层 S_REF: {params['S_REF']} px^2")
    print(f"  FSM 搜索转速: {fsm_speed} °/s")
    print(f"  FSM 到达等待: {FSMConfig.ARRIVED_WAIT_TIME} s")
    print(f"  目标序列:    {' → '.join(FSMConfig.TARGET_COLORS)}")
    print(f"  串口:        {LoopConfig.UART_PORT} @ {LoopConfig.UART_BAUDRATE}")
    print("=" * 62)


# ============================================================================
# 自检: 若直接运行此文件，打印配置摘要
# ============================================================================
if __name__ == "__main__":
    print_config_summary()
