# -*- coding: utf-8 -*-
"""
=============================================================================
 logger.py — 实验数据日志记录模块
=============================================================================
 项目:   多模态仿生电鳐水下视觉巡航控制系统
 平台:   树莓派 4B (大脑) — Python 3.x
 职责:   全量记录每一帧的所有中间变量，任务结束后导出为 CSV
         供后续实验分析、轨迹重建、统计检验和科研绘图使用

 记录字段 (对应项目计划书附录 C 数据采集模板):
   - 时间戳, 帧序号
   - 感知层输出: u (px), S (px^2)
   - 解算层输出: target_yaw (°), target_surge (%)
   - 决策层输出: fsm_mode (0/1/2), final_yaw, final_surge
   - 任务状态: current_color, color_index
   - 性能指标: dt (ms), fps

 输出格式:
   - 每帧一行 CSV
   - 文件名: YYYY-MM-DD_HH-MM_Mode-C_<run_id>.csv
   - 保存在 config.LoopConfig.LOG_DIR
=============================================================================
"""

import csv
import os
import time
import threading
from typing import Optional

import config
import utils


# ============================================================================
# CSV 列定义
# ============================================================================
CSV_HEADER = [
    # 时间与帧序号
    "timestamp_s",       # 任务开始后的累计秒数
    "frame_id",          # 帧序号
    "dt_ms",             # 帧间隔 (ms)

    # 感知层输出
    "u_px",              # 目标横向像素坐标
    "S_px2",             # 目标像素面积
    "detected",          # 是否检测到目标 (0/1)

    # 解算层输出
    "target_yaw_deg",    # 期望偏航角 (°)
    "target_surge_pct",  # 期望推力 (%)
    "error_u_px",        # 横向像素偏差
    "error_S_px2",       # 纵向面积偏差
    "dS_dt_px2_s",       # 面积变化率

    # 决策层输出
    "fsm_mode",          # FSM 状态 (0=ARRIVED, 1=TRACKING, 2=SEARCHING)
    "final_yaw_deg",     # 最终偏航角指令
    "final_surge_pct",   # 最终推力指令

    # 任务状态
    "current_color",     # 当前目标颜色
    "color_index",       # 颜色索引

    # 性能指标
    "fps",               # 当前帧率
]


# ============================================================================
# 日志记录器
# ============================================================================
class ExperimentLogger:
    """
    实验日志记录器 — 全量帧级数据采集

    使用:
        logger = ExperimentLogger(run_id="Test001", mode="C")
        logger.start()
        while True:
            logger.record_frame(...)
        logger.save()

    线程安全: record_frame() 可在主循环中高频调用
    """

    def __init__(self, run_id: str = "default", mode: str = "C"):
        """
        初始化日志记录器

        参数:
            run_id: 运行标识（如 "Test001", "Exp1_Scene3"）
            mode:   模态标识 ("A"/"B"/"C")
        """
        self.run_id = run_id
        self.mode = mode
        self.log_dir = config.LoopConfig.LOG_DIR

        # 帧级数据缓冲区
        self._buffer: list = []
        self._lock = threading.Lock()

        # 统计数据
        self.frame_count = 0
        self.detect_count = 0
        self.miss_count   = 0

        # 启动时间
        self._start_time: Optional[float] = None

        # 文件路径
        self._filepath: Optional[str] = None

    # ------------------------------------------------------------------
    def start(self):
        """
        开始记录 — 创建日志目录，记录启动时间戳

        （不立即创建 CSV，等到 save() 时再写入磁盘
          以节省树莓派 SD 卡 I/O 带宽）
        """
        os.makedirs(self.log_dir, exist_ok=True)
        self._start_time = time.perf_counter()
        self.frame_count = 0
        self._buffer.clear()
        print(f"[Logger] 日志开始记录 (Run ID: {self.run_id}, Mode: {self.mode})")

    # ------------------------------------------------------------------
    def record_frame(
        self,
        u: Optional[float],
        S: Optional[float],
        target_yaw: float,
        target_surge: float,
        fsm_mode: int,
        final_yaw: float,
        final_surge: float,
        current_color: str,
        color_index: int,
        dt: float,
        fps: float,
        controller_debug: Optional[dict] = None,
    ):
        """
        记录一帧的完整数据

        参数: 与主循环中各模块输出一一对应
        """
        if self._start_time is None:
            return

        timestamp = time.perf_counter() - self._start_time
        detected  = 1 if (u is not None and S is not None) else 0

        # 解算层调试信息
        debug = controller_debug or {}

        row = [
            f"{timestamp:.4f}",
            self.frame_count,
            f"{dt * 1000:.2f}",
            f"{u:.1f}"        if u is not None else "NaN",
            f"{S:.0f}"        if S is not None else "NaN",
            detected,
            f"{target_yaw:.2f}",
            f"{target_surge:.1f}",
            f"{debug.get('error_u', 0):.2f}",
            f"{debug.get('error_S', 0):.1f}",
            f"{debug.get('dS_dt', 0):.2f}",
            fsm_mode,
            f"{final_yaw:.2f}",
            f"{final_surge:.1f}",
            current_color,
            color_index,
            f"{fps:.2f}",
        ]

        with self._lock:
            self._buffer.append(row)
            self.frame_count += 1

            if u is not None and S is not None:
                self.detect_count += 1
            else:
                self.miss_count += 1

    # ------------------------------------------------------------------
    def save(self) -> Optional[str]:
        """
        将缓冲区中所有帧数据写入 CSV 文件

        返回:
            CSV 文件路径，或 None（无数据时）

        文件名格式: 2026-07-15_14-32_Mode-C_Run001.csv
        """
        if not self._buffer:
            print("[Logger] 无数据可保存")
            return None

        # 构造文件名
        time_str = utils.timestamp_str()
        filename = f"{time_str}_Mode-{self.mode}_{self.run_id}.csv"
        self._filepath = os.path.join(self.log_dir, filename)

        with self._lock:
            with open(self._filepath, 'w', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow(CSV_HEADER)
                writer.writerows(self._buffer)

        total_frames = len(self._buffer)
        detect_rate  = self.detect_count / max(total_frames, 1) * 100

        print(f"\n[Logger] 日志已保存: {self._filepath}")
        print(f"[Logger]   总帧数: {total_frames}")
        print(f"[Logger]   检测帧: {self.detect_count} ({detect_rate:.1f}%)")
        print(f"[Logger]   丢失帧: {self.miss_count}")

        # 清空缓冲区释放内存
        self._buffer.clear()

        return self._filepath

    # ------------------------------------------------------------------
    def get_summary(self) -> dict:
        """返回当前日志摘要"""
        total = max(self.frame_count, 1)
        return {
            "run_id":       self.run_id,
            "mode":         self.mode,
            "total_frames": self.frame_count,
            "detect_frames": self.detect_count,
            "miss_frames":  self.miss_count,
            "detect_rate":  self.detect_count / total * 100,
            "elapsed_s":    time.perf_counter() - self._start_time
                            if self._start_time else 0,
        }

    # ------------------------------------------------------------------
    @property
    def filepath(self) -> Optional[str]:
        """最近一次保存的 CSV 文件路径"""
        return self._filepath


# ============================================================================
# 自检
# ============================================================================
if __name__ == "__main__":
    print("=== logger.py 模块自检 ===\n")

    logger = ExperimentLogger(run_id="SelfCheck", mode="C")
    logger.start()

    # 模拟 10 帧数据
    import random
    for i in range(10):
        has_target = i % 3 != 0  # 每 3 帧丢 1 帧
        logger.record_frame(
            u=380.0 + random.uniform(-10, 10) if has_target else None,
            S=3000.0 + i * 500 if has_target else None,
            target_yaw=random.uniform(-15, 15),
            target_surge=random.uniform(30, 90),
            fsm_mode=i % 3,
            final_yaw=random.uniform(-10, 10),
            final_surge=random.uniform(30, 85),
            current_color="red",
            color_index=0,
            dt=0.033,
            fps=30.0,
            controller_debug={"error_u": 5.0, "error_S": 1000.0, "dS_dt": 200.0},
        )

    # 保存
    filepath = logger.save()

    if filepath and os.path.exists(filepath):
        # 打印 CSV 前几行
        with open(filepath, 'r', encoding='utf-8') as f:
            lines = f.readlines()[:4]
        print(f"\nCSV 内容预览 ({filepath}):")
        for line in lines:
            print(f"  {line.rstrip()}")

        # 清理测试文件
        os.remove(filepath)
        print(f"\n[OK] 自检通过 (测试文件已清理)")
    else:
        print("\n✗ 文件写入失败")
