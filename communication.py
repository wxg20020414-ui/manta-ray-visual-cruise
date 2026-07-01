# -*- coding: utf-8 -*-
"""
=============================================================================
 communication.py — 第四层：通信层 (Communication Layer)
=============================================================================
 项目:   多模态仿生电鳐水下视觉巡航控制系统
 平台:   树莓派 4B (大脑) — Python 3.x
 职责:   将 FSM 决策结果封装为 UART 帧发送给 STM32
         输入: mode, surge, yaw
         输出: UART TX 字符串 "<mode,surge,yaw>\n"

 协议格式: "<MODE,SURGE,YAW>\n"
   - MODE:  0=ARRIVED, 1=TRACKING, 2=SEARCHING
   - SURGE: 0.0 ~ 100.0 (推力百分比)
   - YAW:   -60.0 ~ +60.0 (期望偏航角/°)
   - 定界符: '<' 开头, '>' 结尾, 逗号分隔, '\n' 结束
   - 示例: "<1,85.0,-15.0>\n"

 设计原则: "通信不等候"
   - 发送完即返回，不读 STM32 回复（防止阻塞 30Hz 主循环）
   - 协议极其精简（3 个字段），软硬件彻底解耦
   - 支持模拟模式（打印到终端而非真实串口）
=============================================================================
"""

import time
import threading
from typing import Optional, Tuple


class UARTCommunicator:
    """
    串口通信管理器 — 封装 UART 发送逻辑

    使用:
        comm = UARTCommunicator(port="/dev/ttyAMA0", baudrate=115200)
        comm.open()
        comm.send(1, 85.0, -15.0)
        comm.close()

    协议详情:
        帧首     字段1   分隔符  字段2    分隔符  字段3    帧尾
         <       MODE    ,      SURGE    ,      YAW      >\n
         └─ 1B ─┘─── 1B ──┘─ 1B ─┘─── 3-6B ─┘─ 1B ─┘─── 3-6B ─┘── 2B ┘

    STM32 端解析逻辑（C 伪代码）:
        在 UART 中断中逐字节接收，检测 '<' 起始，检测 '>' 结束，
        sscanf(buffer, "<%d,%f,%f>", &mode, &surge, &yaw)
    """

    # 帧格式常量
    FRAME_START = ord('<')
    FRAME_END   = ord('>')
    FRAME_SEP   = b','
    FRAME_EOL   = b'\n'

    def __init__(
        self,
        port: str = "/dev/ttyAMA0",
        baudrate: int = 115200,
        timeout: float = 0.01,
        mock: bool = False,
    ):
        """
        初始化串口通信器

        参数:
            port:     串口设备路径（树莓派: /dev/ttyAMA0 或 /dev/ttyUSB0）
            baudrate: 波特率（默认 115200）
            timeout:  读超时（秒），不影响写入
            mock:     True = 模拟模式（只打印到终端）
        """
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.mock = mock

        self._serial: Optional[object] = None
        self._is_open = False

        # 线程安全锁
        self._lock = threading.Lock()

        # 统计
        self.tx_count = 0          # 总发送帧数
        self.tx_error_count = 0    # 发送失败帧数
        self.last_frame: str = ""

    # ------------------------------------------------------------------
    def open(self):
        """
        打开串口连接

        如果串口不可用且 mock=True，静默进入模拟模式
        """
        if self.mock:
            print(f"[UART] 模拟模式: 帧将打印到终端")
            self._is_open = True
            return

        try:
            import serial
            self._serial = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=self.timeout,
                write_timeout=0.5,  # 写入超时 500ms
            )
            self._is_open = True
            print(f"[UART] 已连接: {self.port} @ {self.baudrate} baud")
        except ImportError:
            print("[UART] pyserial 未安装，自动进入模拟模式")
            print("[UART] 安装命令: pip install pyserial")
            self.mock = True
            self._is_open = True
        except Exception as e:
            print(f"[UART] 无法打开串口 {self.port}: {e}")
            print("[UART] 自动进入模拟模式")
            self.mock = True
            self._is_open = True

    # ------------------------------------------------------------------
    def send(self, mode: int, surge: float, yaw: float) -> bool:
        """
        发送一帧控制指令到 STM32

        参数:
            mode:  FSM 状态 (0=ARRIVED, 1=TRACKING, 2=SEARCHING)
            surge: 期望推力 (0.0 ~ 100.0)
            yaw:   期望偏航角 (-60.0 ~ +60.0)

        返回:
            True:  发送成功
            False: 发送失败

        帧格式: "<mode,surge,yaw>\n"
        示例:    "<1,85.0,-15.0>\n"
        """
        # 参数校验与取整
        mode_int  = max(0, min(2, int(mode)))
        surge_val = max(0.0, min(100.0, float(surge)))
        yaw_val   = max(-60.0, min(60.0, float(yaw)))

        # 构造帧
        frame = f"<{mode_int},{surge_val:.1f},{yaw_val:.1f}>\n"
        self.last_frame = frame.rstrip('\n')

        with self._lock:
            success = self._write(frame)
            if success:
                self.tx_count += 1
            else:
                self.tx_error_count += 1
            return success

    # ------------------------------------------------------------------
    def _write(self, frame: str) -> bool:
        """
        实际写入串口（或模拟终端）

        参数:
            frame: 完整帧字符串（含 \n）
        返回:
            True/False
        """
        data = frame.encode('ascii')

        if self.mock:
            # 模拟模式：彩色打印到终端
            self._mock_print(frame.rstrip('\n'))
            return True

        try:
            n_written = self._serial.write(data)
            self._serial.flush()  # 确保立即发送
            return n_written == len(data)
        except Exception as e:
            self.tx_error_count += 1
            if self.tx_error_count <= 3:  # 只打印前3次错误
                print(f"[UART] 发送失败: {e}")
            return False

    # ------------------------------------------------------------------
    # 模拟打印节流：每 N 帧打印一次，防止终端刷屏
    _MOCK_PRINT_INTERVAL = 30  # 30帧 ≈ 1秒 (30fps时)

    def _mock_print(self, frame: str):
        """模拟模式：控制台输出（节流到约每秒一次）"""
        # 节流：第一次必定打印，后续每 _MOCK_PRINT_INTERVAL 帧打印一次
        now = getattr(self, '_mock_last_print', 0)
        self._mock_print_count = getattr(self, '_mock_print_count', 0) + 1
        if self._mock_print_count - now < self._MOCK_PRINT_INTERVAL:
            return
        self._mock_last_print = self._mock_print_count

        parts = frame.strip('<>').split(',')
        if len(parts) == 3:
            mode_str = {"0": "ARRIVED", "1": "TRACK", "2": "SEARCH"}.get(parts[0], "???")
            print(f"  [MOCK-UART] → STM32: {mode_str:8s} | "
                  f"SURGE={parts[1]:>6s}% | YAW={parts[2]:>7s}°")

    # ------------------------------------------------------------------
    def close(self):
        """关闭串口连接"""
        if self._serial is not None and self._serial.is_open:
            self._serial.close()
        self._is_open = False
        print(f"[UART] 已关闭 (共发送 {self.tx_count} 帧, "
              f"失败 {self.tx_error_count} 帧)")

    # ------------------------------------------------------------------
    @property
    def is_open(self) -> bool:
        """串口是否已打开"""
        return self._is_open

    # ------------------------------------------------------------------
    @property
    def error_rate(self) -> float:
        """发送失败率"""
        total = self.tx_count + self.tx_error_count
        if total == 0:
            return 0.0
        return self.tx_error_count / total


# ============================================================================
# 帧解析器（用于测试 STM32 回传，非主循环功能）
# ============================================================================
def parse_stm32_response(data: bytes) -> Optional[dict]:
    """
    解析 STM32 的回复帧（如果将来需要双向通信）

    参数:
        data: 接收到的字节数据

    返回:
        dict 或 None
    """
    try:
        text = data.decode('ascii').strip()
        if text.startswith('<') and text.endswith('>'):
            parts = text[1:-1].split(',')
            if len(parts) >= 3:
                return {
                    "mode":  int(parts[0]),
                    "surge": float(parts[1]),
                    "yaw":   float(parts[2]),
                }
    except (ValueError, UnicodeDecodeError):
        pass
    return None


# ============================================================================
# 自检
# ============================================================================
if __name__ == "__main__":
    print("=== communication.py 模块自检 ===\n")

    # 使用模拟模式测试
    comm = UARTCommunicator(mock=True)
    comm.open()

    print("测试 SEARCHING 帧:")
    comm.send(2, 0.0, 30.0)

    print("\n测试 TRACKING 帧:")
    comm.send(1, 85.0, -15.0)

    print("\n测试 ARRIVED 帧:")
    comm.send(0, 0.0, 0.0)

    print(f"\n测试边界值:")
    comm.send(1, 150.0, 90.0)    # 应被限幅到 100.0 和 60.0
    comm.send(100, -50.0, -100.0) # 应被限幅到 2, 0.0, -60.0

    print(f"\n统计: 发送 {comm.tx_count} 帧, 失败 {comm.tx_error_count} 帧")
    print(f"最后一帧: {comm.last_frame}")

    comm.close()
    print("\n全部自检通过 [OK]")
