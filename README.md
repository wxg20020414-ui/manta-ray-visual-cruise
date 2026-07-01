# 多模态仿生电鳐 — 水下视觉巡航控制系统（树莓派端）

```
多模态仿生电鳐水下视觉巡航控制系统
├── main.py              # ★ 主入口 — 启动命令: python main.py --mode C
├── config.py            # ★ 全局配置 — 修改此文件切换模态和参数
├── perception.py        # 第一层：感知层 (OpenCV → u, S)
├── controller.py        # 第二层：解算层 (u, S → target_yaw, target_surge)
├── fsm.py               # 第三层：决策层 (三状态FSM调度)
├── communication.py     # 第四层：通信层 (UART → STM32)
├── logger.py            # 日志记录 (帧级CSV导出)
├── utils.py             # 工具函数 (HSV调试器、FPS、可视化)
├── requirements.txt     # Python 依赖
└── README.md            # 本文档
```

## 一、系统架构

```
摄像头帧 (640×480 RGB)
    │
    ▼
┌──────────────────────────────┐
│  perception.py               │  "极其单纯，不做任何判断"
│  detect(frame, color) → u, S │
└──────────────────────────────┘
    │  u (横坐标 px), S (面积 px²)
    ▼
┌──────────────────────────────┐
│  controller.py               │  "像素→物理量的跨维度翻译"
│  横向: P控制 (Yaw)           │
│  纵向: PD控制 (Surge)        │
└──────────────────────────────┘
    │  target_yaw (°), target_surge (%)
    ▼
┌──────────────────────────────┐
│  fsm.py                      │  "决策不管细节"
│  SEARCHING/TRACKING/ARRIVED  │
└──────────────────────────────┘
    │  mode, final_yaw, final_surge
    ▼
┌──────────────────────────────┐
│  communication.py            │  "通信不等候"
│  send("<MODE,SURGE,YAW>\n")  │
└──────────────────────────────┘
    │
    ▼
  STM32 (小脑) — C, 100Hz+
```

## 二、三种推进模态

| 模态 | 代码 | 巡航速度 | 转弯半径 | 驻留精度 | 描述 |
|------|------|----------|----------|----------|------|
| 纯尾鳍 | `A` | 0.5-0.8 m/s ★★★ | ≥2.0 m ★☆☆ | ±25 cm ★☆☆ | 速度优势但机动性差 |
| 纯胸鳍 | `B` | ≤0.2 m/s ★☆☆ | ≈0 m ★★★ | ±3 cm ★★★ | 精度优势但速度极慢 |
| **多模态** | `C` | 0.5-0.8 m/s ★★★ | ≈0 m ★★★ | ±5 cm ★★★ | **取长补短，帕累托最优** |

## 三、快速开始

### 3.1 安装依赖

```bash
pip install -r requirements.txt
```

### 3.2 启动系统

```bash
# 默认：多模态协同 (Mode C)
python main.py

# 指定模态
python main.py --mode A        # 纯尾鳍
python main.py --mode B        # 纯胸鳍

# 调试模式
python main.py --mock          # 模拟串口（无 STM32 时调试）
python main.py --no-display    # 无 GUI 窗口（SSH 远程）
python main.py --verbose       # 每帧打印控制信息
python main.py --run-id Exp1   # 指定日志 Run ID
```

### 3.3 HSV 标定

```bash
# 启动 HSV 键盘调色器（VNC 兼容，无需鼠标滑块）
python main.py --hsv-tuner red
python main.py --hsv-tuner green
python main.py --hsv-tuner blue
python main.py --hsv-tuner yellow

# 按键说明:
#   q/w      H Low -/+       e/r    H High -/+
#   a/s      S Low -/+       d/f    S High -/+
#   z/x      V Low -/+       c/v    V High -/+
#   t        切换步长          p     打印阈值
#   Esc      退出
# 调准后按 p 将终端输出的阈值复制到 config.py
```

### 3.4 切换模态（不改代码）

仅需修改 `config.py` 中的一行：

```python
CURRENT_MODE = MODE_MULTIMODAL   # 改为 MODE_CAUDAL 或 MODE_PECTORAL
```

或通过命令行 `--mode` 参数。（命令行参数优先级更高。）

## 四、模块职责

| 模块 | 核心类 | 输入 | 输出 | 关键公式/操作 |
|------|--------|------|------|-------------|
| `perception.py` | `PerceptionLayer` | 摄像头帧 (BGR) | (u, S) 或 None | HSV→阈值→轮廓→质心 |
| `controller.py` | `ControllerLayer` | u, S, dt | target_yaw, target_surge | Yaw: K_PY×(320-u) / Surge: PD |
| `fsm.py` | `FiniteStateMachine` | u, S, target_* | mode, final_yaw, final_surge | 三状态切换逻辑 |
| `communication.py` | `UARTCommunicator` | mode, surge, yaw | UART TX 帧 | `<MODE,SURGE,YAW>\n` |
| `logger.py` | `ExperimentLogger` | 所有中间变量 | CSV 文件 | 帧级全量记录 |
| `utils.py` | `HSVTuner`, `FPSCounter` | 摄像头帧/时间 | HSV阈值/FPS | 调试工具集 |
| `config.py` | 参数类 | — | 模态参数 | 集中配置管理 |

## 五、参数调优指南（水下盲调法）

### 5.1 横向增益 K_PY

| 现象 | 原因 | 操作 |
|------|------|------|
| 鱼转弯太慢，迟迟对不齐目标 | K_PY 太小 | ↥ 调大至 1.2× |
| 鱼左右摇头摆动，过冲严重 | K_PY 太大 | ↧ 调小至 0.8× |

### 5.2 纵向 P 增益 K_PS

| 现象 | 原因 | 操作 |
|------|------|------|
| 远处加速不够快 | K_PS 太小 | ↥ 调大 |
| 近处停车太猛冲不到 | K_PS 太大 | ↧ 调小 |

### 5.3 纵向 D 增益 K_DS（刹车预判）

| 现象 | 原因 | 操作 |
|------|------|------|
| 刹车太猛，还没到就停了 | K_DS 太大 | ↧ 调小 |
| 刹车不够，撞墙过冲 | K_DS 太小 | ↥ 调大 |

## 六、日志输出格式

每帧一行 CSV，头部字段：

```
timestamp_s, frame_id, dt_ms, u_px, S_px2, detected,
target_yaw_deg, target_surge_pct, error_u_px, error_S_px2, dS_dt_px2_s,
fsm_mode, final_yaw_deg, final_surge_pct, current_color, color_index, fps
```

日志文件位置：`./logs/YYYY-MM-DD_HH-MM_Mode-C_<run_id>.csv`

## 七、开发与调试

### 7.1 模拟模式（无硬件调试）

```bash
# 在 PC/Mac 上调试逻辑
python main.py --mock --no-display --verbose
```

### 7.2 模块自检

每个模块均可独立运行进行自检：

```bash
python config.py       # 打印当前配置参数
python utils.py        # 工具函数测试
python perception.py   # 感知层单元测试
python controller.py   # 解算层算法验证
python fsm.py          # 状态机逻辑测试
python communication.py # 串口帧格式测试
python logger.py       # 日志写入测试
```

## 八、Git 工作流（修改代码后上传 GitHub）

### 查看改了什么
```bash
git status
git diff
```

### 上传流程（每次修改后）

```bash
# 1. 添加修改的文件
git add main.py utils.py config.py   # 改了什么就 add 什么

# 2. 提交
git commit -m "fix: 修复HSV颜色漂移问题"

# 3. 推送到 GitHub
git push
```

### 常用提交信息格式

| 前缀 | 场景 | 示例 |
|------|------|------|
| `feat:` | 新功能 | `feat: 添加键盘HSV调色器` |
| `fix:` | 修bug | `fix: 修复AREA_ARRIVED误触发` |
| `config:` | 调参 | `config: S_REF调至8000，K_PY调至0.15` |
| `docs:` | 文档 | `docs: 更新README` |

### 小技巧

- 先 `git status` 看看改了哪些文件
- 每次只提交相关的修改，不要一次提交太多
- 提交信息用中文或英文都可以，简洁明了即可

## 九、树莓派重置恢复 Checklist

如果树莓派 SD 卡损坏或需要重置系统，按以下步骤恢复：

### 9.1 系统安装

```bash
# 1. 烧录 Raspberry Pi OS (Bookworm) 到 SD 卡（用 Raspberry Pi Imager）
# 2. 安装必要系统包
sudo apt install -y python3-pip python3-opencv python3-picamera2 git network-manager
# 3. 启用 VNC
sudo systemctl enable vncserver-x11-serviced && sudo systemctl start vncserver-x11-serviced
```

### 9.2 网络配置

```bash
# WiFi 连接（密封舱内使用）
sudo nmcli dev wifi connect "327" password "haohaoxuexi666"
```

### 9.3 恢复代码

```bash
git clone https://github.com/wxg20020414-ui/manta-ray-visual-cruise.git ~/manta-ray-visual-cruise
cd ~/manta-ray-visual-cruise && pip install -r requirements.txt
```

### 9.4 HSV 阈值记录

每次标定好后，将阈值记录在此，重置后直接填回 config.py：

| 颜色 | H Low | H High | S Low | S High | V Low | V High |
|------|-------|--------|-------|--------|-------|--------|
| 红色 | 0/170 | 10/180 | 120 | 255 | 80 | 255 |
| 绿色 | | | | | | |
| 蓝色 | | | | | | |
| 黄色 | | | | | | |

## 十、WiFi 无线维护指南（密封舱场景）

树莓派放入机器鱼密封舱后，通过 WiFi 远程维护，无需网线。

### 10.1 架构

```
电脑 (Windows) --WiFi--> 树莓派 (密封舱内, Python 本地运行)
  SSH / SCP / VNC        摄像头 -> UART -> STM32
  无线更新代码            不依赖云端，全自主运行
```

### 10.2 WiFi 配置

已在 Pi 上配好 WiFi "327"，上电自动连接。

### 10.3 查找 Pi 的 IP

```bash
# 电脑扫描局域网
nmap -sn 192.168.0.0/24   # 找设备 raspberrypi
# 建议路由器后台给 Pi 绑定固定 IP
```

### 10.4 无线更新代码

```bash
# 传文件
scp main.py wxg20020414@PI_IP:~/manta-ray-visual-cruise/
# 远程运行
ssh wxg20020414@PI_IP "cd ~/manta-ray-visual-cruise && python3 main.py"
```

创建 update_pi.bat 一键脚本（在电脑上双击使用）：

```batch
@echo off
set PI_IP=192.168.0.50
set DIR=F:\GitProjects\my-project\code pai\receiving-code-review
scp "%DIR%\main.py" "%DIR%\config.py" wxg20020414@%PI_IP%:~/manta-ray-visual-cruise/
echo OK & pause
```

### 10.5 开机自启（可选）

让 Pi 上电后自动运行，无需 SSH 连接：

```bash
sudo nano /etc/rc.local
# 在 exit 0 前添加：
su - wxg20020414 -c "cd ~/manta-ray-visual-cruise && python3 main.py --no-display &"
```

## 十一、许可证

本项目为 ICRA 2026 投稿预研项目。