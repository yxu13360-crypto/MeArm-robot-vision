# robot-vision

用手机 RTSP 摄像头“看”，用 PC 计算“怎么抓”，再让 MeArm 完成抓放与码垛的视觉机械臂项目。

系统用 **ArUco 四点标定 + HSV 颜色分割** 定位纸面上的红 / 绿 / 蓝方块，在 PC 端完成坐标变换、逆运动学和航点规划，通过串口驱动 Arduino 控制四路舵机。支持单块抓放、按颜色顺序抓放、同色码垛和自动慢速回原位。

![电脑端技术路径示意图](assets/pc_tech_pipeline.png)

## 功能一览

- **动态标定**：每帧检测坐标纸四角的 ArUco 标记，实时计算像素 → 纸面毫米的单应矩阵 `H`
- **颜色定位**：HSV 三色分割、形态学去噪、轮廓面积过滤、质心定位
- **机械臂规划**：纸面坐标 → 机器人坐标 → 两连杆逆运动学 → 舵机角 → 航点序列
- **抓放模式**：任意颜色、指定颜色（`--class`）、颜色顺序（`--order`）、同色码垛（`--stack`）
- **安全机制**：默认 dry-run；可达性 / 舵机角 / 关节限位逐点校验；越界直接拒绝；独立 `--execute` 才打开串口
- **执行反馈**：逐关节等待 Arduino 的 `OK` 应答；夹爪抓取 / 放置后加入 0.8 s / 0.5 s 稳定等待
- **自动回原位**：每次抓放后，三个臂关节以 5°/s 回到 90°，到位后再合爪

## 目录结构

```text
robot-vision/
├─ camera_config.py          摄像头地址读取（环境变量 / .env）
├─ camera_test.py            RTSP / USB 相机预览与最新帧读取
├─ aruco_calibration.py      ArUco 四点检测、稳定判定与单应矩阵
├─ color_detect.py           HSV 颜色识别与纸面坐标标注
├─ mearm_ik.py               几何模型、FK / IK、坐标变换与限位
├─ pick_place.py             抓放 / 顺序抓放 / 同色码垛的规划与执行
├─ arm_control.py            单点 IK、串口调试与单关节测试
├─ serial_console.py         交互式串口控制台（home / status / 单关节）
├─ joint_test.py             单关节小步测试
├─ reset_arm.py              四关节复位到 90°
├─ firmware/mearm_serial/    Arduino UNO 串口控制固件
├─ tools/                    标定纸、接线图、布局图和示意图生成工具，以及烧录脚本
├─ assets/                   打印素材、示意图和布局图
├─ tests/                    不碰硬件的核心回归测试
├─ requirements.txt
├─ .env.example              摄像头配置模板
└─ .gitignore
```

## 快速开始

### 1. 环境

Windows + Python 3.10 及以上（当前在 3.14 下使用）；需要 Arduino UNO。推荐用 VSCode 打开项目目录并选择 `.venv` 解释器。

```powershell
cd robot-vision
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

如果 PowerShell 禁止激活脚本，不必激活虚拟环境，直接使用 `.venv\Scripts\python.exe` 即可。需要使用 `python` 简写时：

```powershell
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
.\.venv\Scripts\Activate.ps1
```

### 2. 配置摄像头

仓库不保存真实的 RTSP 地址或密码。复制模板，填入自己的摄像头源（USB 相机索引，或 RTSP/HTTP URL）；手机端使用任意支持 RTSP 输出的相机应用推流即可。

```powershell
Copy-Item .env.example .env
notepad .env
```

`.env` 示例：

```dotenv
# 本机 USB 相机：填索引 0；手机推流则填完整 RTSP URL
ROBOT_VISION_CAMERA_SOURCE=rtsp://user:password@192.168.1.23:8554/live
```

也可以用环境变量临时覆盖（不会写入文件）：

```powershell
$env:ROBOT_VISION_CAMERA_SOURCE = "rtsp://user:password@192.168.1.23:8554/live"
```

读取优先级：脚本的 `--source` > 环境变量 `ROBOT_VISION_CAMERA_SOURCE` > 项目根目录 `.env` > 默认 `0`（第一个 USB 相机）。`.env` 已被 `.gitignore` 忽略，**不要提交真实地址或密码**。

### 3. 准备 ArUco 坐标纸

打印 [ArUco 坐标纸 PDF](assets/a4_aruco_grid_280x190.pdf)，打印时选择 **100% / 实际大小**，不要“适应页面”；可用尺子核对 50 mm 比例尺。纸张网格为 **280 × 190 mm**，四角标记中心在纸面坐标中为：

| 标记 ID | 位置 | 纸面坐标 (mm) |
|---|---|---:|
| 0 | 左上 | (20, 20) |
| 1 | 右上 | (260, 20) |
| 2 | 右下 | (260, 170) |
| 3 | 左下 | (20, 170) |

纸张没有裁好或打印缩放会让所有毫米坐标系统性地偏大 / 偏小；四个标记必须完整可见。

### 4. 验证摄像头和视觉

```powershell
# 查看实时画面；按 s 保存截图，q / Esc 退出
.\.venv\Scripts\python.exe camera_test.py

# 查看颜色识别和 ArUco 标注；按 m 切换颜色掩膜
.\.venv\Scripts\python.exe color_detect.py

# 用已有截图测试，不弹窗
.\.venv\Scripts\python.exe color_detect.py --image snapshots\pick_target.jpg --no-gui --output snapshots\detect_result.jpg

# 探测本机 USB 相机索引
.\.venv\Scripts\python.exe camera_test.py --list
```

`color_detect.py` 默认每帧重新检测四个 ArUco 标记并计算 `H`，因此手机摄像头移动后，只要四个标记和方块都在画面内，就能继续输出纸面 mm 坐标。只有 ArUco 稳定（默认连续 5 帧、标记中心位移 ≤ 2 px）时才使用标定结果。

识别颜色阈值在 `color_detect.py` 顶部的 `HSV_RANGES` 中；当前只支持纯色、颜色鲜明的红 / 绿 / 蓝方块。

### 5. 布置机械臂与分类盒

当前默认几何参数（`mearm_ik.py`）：

```text
纸面坐标系：原点左上，X 向右，Y 向下，Z 向上；Z=0 为桌面，20 mm 方块中心 Z=10 mm
底座原点：纸面 (140, 225) mm，heading = -90°（机器人 +X 朝纸面 -Y）
连杆：L1 = L2 = 80 mm；L3a = 15 mm；L3b = 55 mm；肩高 H0 = 50 mm
几何：elbow-up（肘上）分支
舵机：base b = 90 + θ，shoulder r = 180 − a1，elbow f = 15 + a2
限位：base 10..170，shoulder 45..180，elbow 10..120，claw 0..120
夹爪：open = 0，grasp = 90，close = 120（用 90 夹取，不要用 120 硬夹方块）
```

![MeArm 布局建议](assets/mearm_layout_suggestion.png)

**抓取安全区**（同时满足全部正常抓放航点的最大矩形）：

```text
X = 36..244 mm（208 mm）     Y = 32..83 mm（51 mm）
```

规划条件是 `H0=50`、`elbow-up`、预抓取 `Z=30`、侧向回退 10 mm、`f=15+a2` 且 `f≥10°`。该矩形是使所有常规航点（包括三种分类盒）都能通过 `build_plan` 的最大矩形。实际摆放建议在边界内留约 2 mm 余量。更细的公式与数值例子见 [IK 几何示意图](assets/ik_geometry_side.png) 和 [纸面→机器人俯视图](assets/ik_paper_to_robot.png)。

分类盒 / 放置点（纸面坐标与释放高度，`pick_place.py`）：

| 颜色 | 纸面 (X, Y) mm | 释放 Z mm |
|---|---:|---:|
| red | (310, 150) | 55 |
| green | (−40, 180) | 55 |
| blue | (−40, 110) | 40 |

### 6. 接线、烧录固件

接线（`base` 旋转底座、`r` 大臂、`f` 小臂、`c` 夹爪）：

| 舵机 | 信号线接 Arduino UNO |
|---|---:|
| base | D11 |
| rArm（shoulder / 大臂） | D10 |
| fArm（elbow / 小臂） | D9 |
| claw | D6 |

所有舵机红线 → 外部 5 V 电源正极，棕 / 黑线 → 外部电源地；UNO 的 GND 也要与外部电源共地。**不要用 UNO 的 5 V 引脚直接带四个舵机。** 外部电源建议 ≥3 A（调试可限流）。

![MeArm 接线图](assets/mearm_wiring.png)

烧录 `firmware/mearm_serial/mearm_serial.ino`（先关闭 Arduino IDE 串口监视器和其他占用串口的程序）：

```powershell
.\tools\flash_mearm.cmd COM4
```

脚本会优先使用 PATH 里的 `arduino-cli`，否则使用 Arduino IDE 自带的 CLI。也可以直接在 Arduino IDE 打开该 `.ino` 并选择 Arduino UNO 上传。源码固件限位与 PC 端 `ServoLimits` 一致。

固件串口参数：**9600 baud、ASCII、换行结束**；关节命令为小写字母 + 角度。常用命令：

| 命令 | 作用 |
|---|---|
| `b90` / `r90` / `f90` / `c90` | 单关节到目标角并等待到位；完成回 `OK`，越界回 `ERR ...` |
| `status` 或 `?` | 查询当前目标角度 |
| `home` 或 `h` | 三个臂关节以 5°/s 回 90°，到位后再把夹爪合到 90° |
| `reset` 或 `r` | 按普通速度回初始姿态并停止 |
| `start` 或 `s`；`stop` 或 `p` | 启停内置演示序列（复刻原 Mearm1.ino 的 9 个姿态，四轴同步约 83°/s） |

手动 `b/r/f/c` 速度：底座 5°/s，大臂 / 小臂 10°/s，夹爪直接写入。`start` 演示为了复刻原序列会直接写入超出常规限位的姿态（如 `b0`、`c120`），只应在清空周围并确认安全时使用；日常抓放程序不会调用它。

> 打开串口时 Arduino 会复位，四个关节回到 90°。上电前请让机械臂处于空闲、无遮挡状态。

### 7. 先试算，再抓放

以下命令都默认 **dry-run**：只等待视觉目标、打印航点和舵机角，不打开串口、不发送运动。确认无误后再加上 `--port COM4 --execute`。

```powershell
# 单次抓放（任意颜色；等待稳定目标最多 30 秒）
.\.venv\Scripts\python.exe pick_place.py --timeout 30

# 只抓绿色
.\.venv\Scripts\python.exe pick_place.py --class green --timeout 30

# 按红 → 蓝 → 绿顺序，每个目标单独等待
.\.venv\Scripts\python.exe pick_place.py --order red blue green --timeout 30

# 同色码垛：安全区内必须刚好有两块指定颜色
.\.venv\Scripts\python.exe pick_place.py --stack red --timeout 30

# 实际执行（示例；确认现场安全后使用）
.\.venv\Scripts\python.exe pick_place.py --port COM4 --class green --timeout 30 --execute
.\.venv\Scripts\python.exe pick_place.py --port COM4 --order red blue green --timeout 30 --execute
.\.venv\Scripts\python.exe pick_place.py --port COM4 --stack red --timeout 30 --execute
```

`--class`、`--order`（别名 `--sequence`）和 `--stack` 互斥；`--execute` 需要同时提供 `--port`。`--show` 可显示相机标注窗口；`--grip-angle` 可临时覆盖默认的 90° 夹取角。

普通抓放流程（每个航点都先校验 IK 和限位）：

```text
ArUco 稳定 + 目标连续 3 帧稳定（位移 ≤ 5 mm）
  → pre_grasp：Z=30，沿底座→目标方向回退 10 mm
  → extend_01..09：Z=10，分 9 小步径向伸向方块
  → grasp：Z=10，夹爪到 90°，等待 0.8 s
  → lift（Z=30）→ lift_high（Z=80）
  → bin_approach（Z=55）→ bin_drop（红/绿 Z=55，蓝 Z=40），夹爪到 0°，等待 0.5 s
  → bin_retreat（Z=55）→ 自动慢速回原位
```

同色码垛流程（安全区内同色方块必须 **恰好 2 块**）：

```text
按纸面 X 排序：X 较大的方块作为源块，X 较小的方块作为底块
  → 抓起源块 → lift Z=30 → lift_high Z=50
  → 在 Z=50 用 30 小步水平插值移动到目标上方（stack_move_01..29）
  → stack_place：Z=30，放在底块中心上方 20 mm 处，松爪 0.5 s
  → stack_retreat：Z=50 → 自动慢速回原位
```

多个候选方块时，普通抓放会优先选择离底座最近的合格目标。默认夹爪抓取角来自 `ServoCalibration.claw_grasp=90°`。

## 手动调试

### 交互式串口控制台

```powershell
.\.venv\Scripts\python.exe serial_console.py --port COM4 --execute
```

进入 `arm>` 后可输入：

```text
c0          张开夹爪
c90         夹取方块
f50.7       小臂（elbow）到 50.7°
r161.8      大臂（shoulder）到 161.8°
b91.6       底座到 91.6°
status      查询当前角度
home        慢速回原位（臂先回 90°，到位后再合爪）
quit        关闭串口
```

### 单点 IK 试算与移动

```powershell
# 只计算，不动机械臂
.\.venv\Scripts\python.exe arm_control.py --paper 134.5 32.4 10

# 确认安全后移动到纸面坐标 (134.5, 32.4) mm，高度 Z=10 mm
.\.venv\Scripts\python.exe arm_control.py --port COM4 --paper 134.5 32.4 10 --execute

# 查看串口、发送单个关节、开关夹爪
.\.venv\Scripts\python.exe arm_control.py --list-ports
.\.venv\Scripts\python.exe arm_control.py --port COM4 --joint f --angle 51 --execute
.\.venv\Scripts\python.exe arm_control.py --port COM4 --open --execute
```

### 单关节小步测试 / 复位

```powershell
# 先看计划，不发送
.\.venv\Scripts\python.exe joint_test.py --joint f --start 90 --end 60 --step -5

# 清空机械臂周围后，再加串口并执行
.\.venv\Scripts\python.exe joint_test.py --port COM4 --joint f --start 90 --end 60 --step -5 --execute

# 四关节依次到 90°（打开串口本身也会触发固件复位）
.\.venv\Scripts\python.exe reset_arm.py --port COM4 --execute
```

复位优先使用 `home`：它会保持当前夹爪角度不提前合爪，等三个臂关节回到 90° 后才合爪。旧固件不支持 `home` 时，`pick_place.py` 和串口控制台会自动回退到 PC 端分步慢速回原位；建议仍然烧录当前固件。

## 安全须知

- **默认 dry-run**。只有显式加 `--execute` 并给出 `--port` 才会打开串口、驱动舵机。
- 打开串口会使 Arduino 复位，四轴先回 90°。上电前确认机械臂周围没有障碍物，并固定底座。
- 先空载、再单关节小步、最后才装方块抓取；不要无人值守运行。
- 舵机使用独立 5 V 电源、与 UNO 共地；不要用 UNO 的 5 V 直接带四个舵机。出现堵转、打齿或异味立即断电。
- 当前 `ServoCalibration` 的零位 / 方向是默认标定值，新机械臂或换舵机后需要小角度复核；IK 结果超出 `ServoLimits` 时程序拒绝发送。
- 只把方块放在安全区内；码垛前确认同色方块只有两块、且两块都在安全区内。不要把 `--grip-angle` 设到 120° 硬夹。
- `start` 内置演示会绕开平时的软件限位，只用于确认安全后的空载演示，和视觉抓放流程无关。
- 不要提交 `.env`、真实摄像头地址 / 密码或个人路径；`snapshots/` 也会被 Git 忽略。

## 工程检查与图件生成

回归测试不需要相机、串口或机械臂：

```powershell
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
```

重新生成示意图：

```powershell
.\.venv\Scripts\python.exe tools\make_pc_pipeline_diagram.py   # assets/pc_tech_pipeline.png
.\.venv\Scripts\python.exe tools\make_ik_diagram.py             # assets/ik_geometry_side.png, ik_paper_to_robot.png
.\.venv\Scripts\python.exe tools\suggest_mearm_layout.py       # assets/mearm_layout_suggestion.png
.\.venv\Scripts\python.exe tools\make_wiring_diagram.py        # assets/mearm_wiring.png
.\.venv\Scripts\python.exe tools\make_aruco_grid.py            # assets/a4_aruco_grid_280x190.png
```

示意图工具使用 Windows 系统自带字体（微软雅黑 / Consolas）；在其他系统运行时需要调整字体路径。`assets/a4_aruco_grid_280x190.pdf` 是打印版，重新生成 PNG 不会自动更新 PDF。

## 当前实现边界

- 相机标定是平面的单应变换：ArUco 必须全部在画面内；遮挡或强光会造成瞬时 `missing`。
- 颜色检测只适用于纯色、光照稳定的红 / 绿 / 蓝方块；阈值变化时可调 `HSV_RANGES`。相机角度、反光或阴影会影响面积 / 质心。
- 机械臂是开环舵机 + 串口 `OK` 到位应答，不回读编码器；执行前需要实际标定安全高度和舵机零位。
- 多色顺序抓放按 `--order` 依次等待每个颜色；不会自动搬运或重新排列已放好的方块（同色码垛除外）。
- Python 代码在 Windows 下开发与测试；Arduino 烧录脚本和字体依赖均为 Windows 环境。
