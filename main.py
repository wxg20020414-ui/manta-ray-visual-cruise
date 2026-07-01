# -*- coding: utf-8 -*-
"""
=============================================================================
 main.py — 主入口 + 主控制循环
=============================================================================
 项目:   多模态仿生电鳐水下视觉巡航控制系统
 平台:   树莓派 4B (大脑) — Python 3.x, ~30Hz
 版本:   V1.0 — 2026年7月

 主循环时序:
   帧1: 感知(10-15ms) → 解算(<1ms) → FSM(<1ms) → 通信(1-2ms) → 等待剩余
   帧2: 感知(10-15ms) → 解算(<1ms) → FSM(<1ms) → 通信(1-2ms) → 等待剩余
   ...
   每帧总耗时 ≈ 18ms，远低于 33ms (30Hz 上限)
   瓶颈在 OpenCV HSV 转换 + 轮廓检测

 四层数据流:
   摄像头帧 ──→ [感知层] ──→ u, S
                              │
                              ▼
                       [解算层] ──→ target_yaw, target_surge
                                      │
                                      ▼
                               [决策层/FSM] ──→ mode, final_yaw, final_surge
                                                  │
                                                  ▼
                                          [通信层] ──→ UART TX → STM32

 启动方式:
   python main.py                    # 正常启动（当前模态）
   python main.py --mode A           # 指定模态 A
   python main.py --mode B           # 指定模态 B
   python main.py --mode C           # 指定模态 C
   python main.py --mock             # 模拟模式（无硬件）
   python main.py --no-display       # 不显示调试窗口（节省 CPU）
=============================================================================
"""

import sys
import os
import time
import signal
import argparse
import traceback
from typing import Optional, Tuple
import cv2

# 树莓派摄像头库（libcamera 后端）
try:
    from picamera2 import Picamera2
    _HAS_PICAMERA = True
except ImportError:
    _HAS_PICAMERA = False

# 将当前目录加入 Python 路径
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import config
from config import MODE_CAUDAL, MODE_PECTORAL, MODE_MULTIMODAL
from perception import PerceptionLayer
from controller import ControllerLayer
from fsm import FiniteStateMachine, FSMState
from communication import UARTCommunicator
from logger import ExperimentLogger
from utils import FPSCounter, draw_debug_overlay, timestamp_str


# ============================================================================
# 全局标志（用于信号处理）
# ============================================================================
_running = True


def signal_handler(sig, frame):
    """捕获 Ctrl+C，优雅退出"""
    global _running
    print("\n[Main] 收到停止信号，正在退出...")
    _running = False


signal.signal(signal.SIGINT, signal_handler)
signal.signal(signal.SIGTERM, signal_handler)


# ============================================================================
# 摄像头初始化
# ============================================================================
def init_camera(
    index: int = 0,
    width: int = 640,
    height: int = 480,
    simulation_mode: bool = False,
    sim_video_path: Optional[str] = None,
):
    """
    初始化摄像头

    返回:
        picamera2 对象（真实模式）或 cv2.VideoCapture 对象（模拟模式）
    """
    if simulation_mode and sim_video_path:
        source = sim_video_path
        print(f"[Camera] 模拟模式: 回放视频 {sim_video_path}")
        cap = cv2.VideoCapture(source)
        if not cap.isOpened():
            raise RuntimeError(f"无法打开模拟视频: {source}")
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        return cap

    # 真实模式：使用 picamera2（Camera Module 3 在 Bookworm 上的标准接口）
    print(f"[Camera] 真实模式: picamera2 @ {width}x{height}")
    if not _HAS_PICAMERA:
        raise RuntimeError("picamera2 不可用，请安装: sudo apt install python3-picamera2")

    picam2 = Picamera2()
    cfg = picam2.create_preview_configuration(
        main={"size": (width, height), "format": "XBGR8888"}
    )
    picam2.configure(cfg)
    picam2.start()
    time.sleep(0.5)  # 等待自动曝光稳定

    # 锁定自动曝光和自动白平衡 — 防止摄像头参数漂移导致HSV色偏
    picam2.set_controls({
        "AeEnable": False,        # 锁定曝光（用当前值）
        "AwbEnable": False,       # 锁定白平衡（用当前值）
    })
    print(f"[Camera] 已锁定曝光/AWB (防HSV漂移)")

    print(f"[Camera] picamera2 已启动")
    return picam2


# ============================================================================
# 单帧处理流水线
# ============================================================================
def process_frame(
    frame,
    perception: PerceptionLayer,
    controller: ControllerLayer,
    fsm: FiniteStateMachine,
    dt: float,
) -> Tuple[int, float, float, Optional[float], Optional[float], float, float]:
    """
    四层处理流水线 — 单帧完整处理

    参数:
        frame:        BGR 摄像头帧
        perception:   感知层实例
        controller:   解算层实例
        fsm:          FSM 决策层实例
        dt:           帧间隔 (秒)

    返回:
        (mode, final_yaw, final_surge, u, S, target_yaw, target_surge)
    """
    # ================================================================
    # 第一层：感知 — 摄像头帧 → (u, S)
    # ================================================================
    u, S = perception.detect(frame)

    # ================================================================
    # 第二层：解算 — (u, S) → (target_yaw, target_surge)
    # ================================================================
    target_yaw, target_surge = controller.translate(u, S, dt)

    # ================================================================
    # 第三层：决策 — FSM 战术调度
    # ================================================================
    mode, final_yaw, final_surge = fsm.decide(u, S, target_yaw, target_surge)

    return mode, final_yaw, final_surge, u, S, target_yaw, target_surge


# ============================================================================
# 主控制循环
# ============================================================================
def main_loop(
    mode: str = MODE_MULTIMODAL,
    mock_uart: bool = False,
    show_display: bool = True,
    run_id: Optional[str] = None,
):
    """
    主控制循环 — 启动所有子系统并运行四层处理流水线

    参数:
        mode:         模态选择 ("A"/"B"/"C")
        mock_uart:    是否模拟串口
        show_display: 是否显示调试窗口
        run_id:       运行标识（用于日志文件名）
    """
    global _running

    # ================================================================
    # 0. 打印配置信息
    # ================================================================
    config.CURRENT_MODE = mode
    config.print_config_summary()

    # ================================================================
    # 1. 初始化各子系统
    # ================================================================
    print("\n[Main] 正在初始化子系统...")

    # 摄像头
    cap = init_camera(
        index=config.CameraConfig.CAMERA_INDEX,
        width=config.CameraConfig.FRAME_WIDTH,
        height=config.CameraConfig.FRAME_HEIGHT,
        simulation_mode=config.DebugConfig.SIMULATION_MODE,
        sim_video_path=config.DebugConfig.SIMULATION_VIDEO_PATH,
    )

    # 感知层
    perception = PerceptionLayer()
    perception.set_target(config.FSMConfig.TARGET_COLORS[0])
    print(f"[Main] 感知层: OK (初始目标: {perception.target_color})")

    # 解算层
    controller = ControllerLayer(mode=mode)
    print(f"[Main] 解算层: OK (K_PY={controller.K_PY:.3f}, "
          f"K_PS={controller.K_PS:.4f}, K_DS={controller.K_DS:.4f})")

    # FSM
    fsm = FiniteStateMachine(mode=mode)
    print(f"[Main] 决策层: OK (初始状态: {fsm.state_name})")

    # 通信层
    comm = UARTCommunicator(
        port=config.LoopConfig.UART_PORT,
        baudrate=config.LoopConfig.UART_BAUDRATE,
        mock=mock_uart or config.DebugConfig.UART_MOCK_MODE,
    )
    comm.open()
    print(f"[Main] 通信层: OK ({'模拟' if comm.mock else config.LoopConfig.UART_PORT})")

    # 日志
    run_id = run_id or timestamp_str()
    logger = ExperimentLogger(run_id=run_id, mode=mode)
    logger.start()
    print(f"[Main] 日志:    OK (Run ID: {run_id})")

    # 帧率
    fps_counter = FPSCounter(window=30)

    print(f"\n[Main] ★ 主循环启动 — 按 Ctrl+C 停止 ★\n")

    # ================================================================
    # 2. 主循环
    # ================================================================
    last_time = time.perf_counter()
    frame_period = 1.0 / config.LoopConfig.FPS_TARGET

    # 预创建 OpenCV 窗口（显式创建以确保 VNC 中正确显示）
    if show_display:
        win_title = "Manta Ray - Visual Cruise"
        cv2.namedWindow(win_title, cv2.WINDOW_NORMAL)

    try:
        while _running:
            # ---- 帧率控制 ----
            current_time = time.perf_counter()
            elapsed = current_time - last_time

            if elapsed < frame_period:
                # 没到时间 — 短暂休眠
                time.sleep(max(0.001, (frame_period - elapsed) * 0.9))
                continue

            dt = elapsed
            last_time = current_time

            # ---- 读取帧（picamera2 或 cv2） ----
            if isinstance(cap, cv2.VideoCapture):
                ret, frame = cap.read()
                if not ret:
                    print("[Main] 读帧失败，跳过此帧")
                    time.sleep(0.01)
                    continue
            else:
                # picamera2: capture_array() → XBGR8888
                # DRM格式命名中 XBGR 在小端内存中实际是 R,G,B,X 顺序
                # 取前3通道得到 R,G,B → 需要转为 BGR 供 OpenCV 使用
                raw = cap.capture_array()
                raw_bgr = cv2.cvtColor(raw[:, :, :3], cv2.COLOR_RGB2BGR)
                frame = raw_bgr

            # ---- 更新 FSM 目标颜色（FSM 内部可能已切换） ----
            if perception.target_color != fsm.current_color:
                perception.set_target(fsm.current_color)
                if config.DebugConfig.VERBOSE_FRAME:
                    print(f"[Main] 感知层切换目标: → {fsm.current_color}")

            # ---- 四层流水线处理 ----
            mode, final_yaw, final_surge, u, S, target_yaw, target_surge = \
                process_frame(frame, perception, controller, fsm, dt)

            # ---- 发送 UART 指令 ----
            comm.send(mode, final_surge, final_yaw)

            # ---- 更新 FPS ----
            fps_counter.update()

            # ---- 日志记录 ----
            logger.record_frame(
                u=u, S=S,
                target_yaw=target_yaw,
                target_surge=target_surge,
                fsm_mode=mode,
                final_yaw=final_yaw,
                final_surge=final_surge,
                current_color=fsm.current_color,
                color_index=fsm.color_index,
                dt=dt,
                fps=fps_counter.fps,
                controller_debug=controller.debug,
            )

            # ---- 可视化 ----
            if show_display:
                display_frame = draw_debug_overlay(
                    frame=frame,
                    u=u, S=S,
                    target_yaw=target_yaw,
                    target_surge=target_surge,
                    fsm_state=mode,
                    state_name=fsm.state_name,
                    fps=fps_counter.fps,
                    mode_name=f"Mode{mode}",
                    current_color=fsm.current_color,
                    contour=perception.last_contour,
                    controller_debug=controller.debug,
                    final_yaw=final_yaw,
                    final_surge=final_surge,
                )
                cv2.imshow("Manta Ray - Visual Cruise", display_frame)

                key = cv2.waitKey(1) & 0xFF
                if key == ord('q'):
                    print("\n[Main] 用户按 'q' 退出")
                    break
                elif key == ord(' '):
                    # 空格：暂停/继续
                    print("[Main] ⏸ 暂停 (按空格继续)")
                    cv2.waitKey(0)
                    last_time = time.perf_counter()  # 防止 dt 累积

            # ---- 详细日志（调试模式） ----
            if config.DebugConfig.VERBOSE_FRAME:
                detected = "✓" if u is not None else "✗"
                print(f"[{logger.frame_count:06d}] "
                      f"{detected} "
                      f"u={u:6.1f}px " if u else "u=None   ",
                      end="")
                print(f"S={S:6.0f}px² " if S else "S=None   ", end="")
                print(f"→ {fsm.state_name:12s} "
                      f"Yaw={final_yaw:+6.1f}° Surge={final_surge:5.1f}% "
                      f"FPS={fps_counter.fps:4.1f}")

    except KeyboardInterrupt:
        print("\n[Main] Ctrl+C 中断")

    except Exception as e:
        print(f"\n[Main] 异常: {e}")
        traceback.print_exc()

    finally:
        # ================================================================
        # 3. 清理与退出
        # ================================================================
        print("\n[Main] 正在清理资源...")

        # 发送停机指令
        comm.send(0, 0.0, 0.0)
        time.sleep(0.05)
        comm.send(0, 0.0, 0.0)  # 发送两次确保 STM32 收到

        # 保存日志
        csv_path = logger.save()

        # 关闭所有设备
        comm.close()
        # 关闭摄像头
        if isinstance(cap, cv2.VideoCapture):
            cap.release()
        else:
            cap.stop()
            cap.close()
        cv2.destroyAllWindows()

        # 清理 GPIO（如果使用）
        print(f"[Main] GPIO 已释放")
        print(f"[Main] 日志文件: {csv_path}")

        # 打印结束摘要
        summary = logger.get_summary()
        print(f"\n{'='*60}")
        print(f"  任务结束")
        print(f"  模态: {config.get_mode_name(mode)}")
        print(f"  总帧数: {summary['total_frames']}")
        print(f"  检测率: {summary['detect_rate']:.1f}%")
        print(f"  运行时长: {summary['elapsed_s']:.1f}s")
        print(f"{'='*60}")


# ============================================================================
# 命令行入口
# ============================================================================
def parse_args():
    """解析命令行参数"""
    parser = argparse.ArgumentParser(
        description="多模态仿生电鳐 — 水下视觉巡航控制系统 (树莓派端)",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例:
  python main.py                    # 默认模态 C (多模态协同)
  python main.py --mode A           # 纯尾鳍模态
  python main.py --mode B           # 纯胸鳍模态
  python main.py --mock             # 模拟串口（调试用）
  python main.py --no-display       # 不显示窗口（远程 SSH）
  python main.py --run-id Test001   # 指定日志标识
        """,
    )

    parser.add_argument(
        "--mode", "-m",
        type=str,
        choices=["A", "B", "C"],
        default="C",
        help="推进模态: A=纯尾鳍, B=纯胸鳍, C=多模态协同 (默认: C)",
    )
    parser.add_argument(
        "--mock",
        action="store_true",
        help="模拟串口模式（将帧打印到终端而非发送到真实串口）",
    )
    parser.add_argument(
        "--no-display",
        action="store_true",
        help="不显示 OpenCV 调试窗口（SSH 远程连接时使用）",
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="详细模式 — 每帧打印控制信息到终端",
    )
    parser.add_argument(
        "--run-id",
        type=str,
        default=None,
        help="实验运行标识（用于日志文件名）",
    )
    parser.add_argument(
        "--hsv-tuner",
        type=str,
        metavar="COLOR",
        default=None,
        help="启动 HSV 阈值调试器 (颜色名: red/green/blue/yellow)",
    )

    return parser.parse_args()


def main():
    """主入口"""
    args = parse_args()

    # HSV 调试模式：独立运行（键盘控制版，VNC 兼容）
    if args.hsv_tuner:
        from utils import KeyboardHSVTuner
        tuner = KeyboardHSVTuner(args.hsv_tuner)
        print(f"[HSV Tuner] 调试颜色: {args.hsv_tuner}")
        print(f"[HSV Tuner] 键盘控制 — 按 P 打印阈值，ESC 退出")
        tuner.run(camera_index=config.CameraConfig.CAMERA_INDEX, use_picamera=_HAS_PICAMERA)
        return

    # 更新全局配置
    if args.verbose:
        config.DebugConfig.VERBOSE_FRAME = True

    show_display = not args.no_display

    # 启动主循环
    main_loop(
        mode=args.mode,
        mock_uart=args.mock,
        show_display=show_display,
        run_id=args.run_id,
    )


# ============================================================================
if __name__ == "__main__":
    main()
