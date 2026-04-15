# 机械臂编程游戏项目说明

本项目是一个基于 Arduino + Web 的机械臂编程教学系统，包含：
- 实物机械臂控制（串口）
- Blockly 图形化编程闯关游戏
- 传感器判定（格子检测 + 通过检测）
- 本地调试日志记录

适合中学/高校机器人课程中用于讲解顺序、循环、等待、调试和传感器反馈等编程概念。

---

## 1. 项目结构与每个程序的作用

### 1.1 后端与通信
- `app(2).py`
  - Flask + Flask-SocketIO 服务端。
  - 负责网页路由：`/`（控制页）和 `/game`（游戏页）。
  - 负责串口连接 Arduino、发送控制指令、接收固件回传事件。
  - 负责将串口数据转发给前端（如 `BIN`、`PASS`、`POSE_DONE`、`ERR`）。
  - 提供调试日志读写（`debug_log.json`）。

### 1.2 网页前端
- `templates/index.html`
  - 基础调试控制界面。
  - 可连接设备、发送角度/POSE、紧急停止、查看串口日志。
  - 提供脉宽校准（`SERVOMIN/SERVOMAX`）和 PULSE 调试。

- `templates/game.html`
  - Blockly 图形化编程闯关页面。
  - 包含关卡参数显示、生命值、计时器、PASS 判定计数、运行/停止/重置流程。
  - 支持难度切换和关卡切换。

### 1.3 桌面端客户端
- `robot_gui(1).py`
  - PyQt5 桌面控制界面。
  - 通过 Socket.IO 连接后端（默认 `http://localhost:5000`）。
  - 提供基础连接、断开、紧急停止、角度控制与日志显示。

### 1.4 Arduino 固件
- `arduino/robot_arm_game/robot_arm_game.ino`
  - Arduino UNO 固件程序。
  - 通过 PCA9685 控制 5 路舵机（J1/J2/J3/Wrist/Gripper）。
  - 读取三个格子红外传感器和一个通过检测超声波传感器。
  - 实现串口命令协议：`POSE`、`ANGLE`、`CALIB`、`PULSE`、`STOP` 等。
  - 回传事件：`READY`、`BIN <id> <state>`、`PASS +1`、`POSE_DONE`、`ERR ...`。

### 1.5 文档与数据
- `game(1).md`
  - 游戏教学设计说明（硬件场景、6 类积木、5 个关卡任务、教学目标）。

- `关卡要求与判定报告.md`
  - 各关卡通过条件和判定窗口说明。
  - 传感器改造记录与调参建议。

- `debug_log.json`
  - 参数快照和调试动作记录文件。

---

## 2. Requirements（运行依赖）

> 本仓库当前未提供 `requirements.txt`，可按下面安装。

### 2.1 Python 环境
- Python 3.9+（推荐 3.10 或 3.11）

### 2.2 Python 包
后端与桌面端需要：

```bash
pip install flask flask-socketio pyserial pyqt5 python-socketio
```

说明：
- `flask` / `flask-socketio`：Web 服务与实时通信。
- `pyserial`：串口通信。
- `pyqt5`：桌面 GUI。
- `python-socketio`：桌面端 Socket.IO 客户端。

### 2.3 Arduino 依赖库
Arduino IDE 中安装：
- Adafruit PWM Servo Driver Library（依赖 `Adafruit_PWMServoDriver.h`）

`Wire` 为 Arduino 自带库，无需额外安装。

### 2.4 前端依赖
网页使用 CDN，无需本地打包：
- Socket.IO JS
- Blockly
- Chart.js（在控制页中引入）

---

## 3. 游戏介绍

### 3.1 核心玩法
- 玩家通过拖拽积木控制机械臂完成搬运任务。
- 每次挑战有 3 条生命。
- 从第 1 关到第 5 关连续挑战，失败会扣生命并重试当前关。

### 3.2 积木类型（6 类）
- 马达旋转（设置关节角度）
- 夹爪开关（设置夹爪状态）
- 单次运动（执行一次动作）
- 多次运行（循环）
- 速度设定（慢/中/快）
- 等待 X 秒

### 3.3 关卡目标概览
- 第 1 关：任意物体放入投入格，`PASS >= 1`
- 第 2 关：按顺序搬运 1、2 号，`PASS >= 2`
- 第 3 关：循环利用 1、2 号，`PASS >= 4`
- 第 4 关：乱序搬运 2、3、1，`PASS >= 3`
- 第 5 关：2 号归位，要求同时满足：
  - `PASS >= 1`
  - `BIN 2 = 1`（2 号格子最终有物体）

### 3.4 物理计算要点
部分关卡需要学生计算等待时间：

$$t = \frac{L}{v}$$

其中：
- $L$ 为传送带从投入到末端的距离
- $v$ 为传送带速度

---

## 4. 硬件介绍

### 4.1 控制与执行
- Arduino UNO（主控）
- PCA9685 16 路舵机驱动板（I2C，地址默认 `0x40`）
- 机械臂 3 关节 + 腕部 + 夹爪（共 5 路舵机）

默认通道映射（来自固件）：
- CH0：Gripper
- CH1：J3（前臂）
- CH2：J2（大臂）
- CH3：J1（底座）
- CH4：Wrist

### 4.2 传感器
- 3 路格子红外测距传感器（如 GP2Y0A21YK0F）
  - 格子1 -> A0
  - 格子2 -> A1
  - 格子3 -> A2
- 1 路通过检测超声波传感器（Trig -> D10，Echo -> D11）

### 4.3 供电建议
- Arduino 与舵机电源建议分离供电。
- 舵机使用独立稳定 5V 电源，且与 Arduino 共地。
- 初次上电建议先低速调试，确认角度范围与机械限位，避免卡死。

---

## 5. 快速启动

### 5.1 烧录固件
1. 打开 `arduino/robot_arm_game/robot_arm_game.ino`
2. 选择开发板与串口
3. 编译并上传

### 5.2 启动后端
在项目根目录执行：

```bash
python app(2).py
```

默认服务地址：
- http://localhost:5000
- 控制页：`/`
- 游戏页：`/game`

### 5.3 打开前端
- 浏览器访问控制页进行串口连接与调试。
- 浏览器访问游戏页进行闯关教学。

### 5.4 可选：启动桌面端

```bash
python robot_gui(1).py
```

桌面端会连接 `http://localhost:5000`，并通过后端间接控制 Arduino。

---

## 6. 串口协议（简版）

### PC -> Arduino
- `POSE a1 a2 a3 g speed_ms [wrist] [gripper_angle]`
- `ANGLE a1`
- `SETWRIST wrist`
- `CALIB servomin servomax`
- `PULSE channel value`
- `STOP`
- `PING`

### Arduino -> PC
- `READY`
- `BIN <id> <state>`
- `PASS +1`
- `PASS_CM <cm>`（可选调试）
- `POSE_DONE`
- `ERR <message>`

---

## 7. 常见问题

### 7.1 无法连接串口
- 检查 USB 线与端口号。
- 检查驱动（CH340/官方驱动）。
- 检查是否安装 `pyserial`。
- 确认串口未被 Arduino 串口监视器占用。

### 7.2 PASS 计数不稳定
- 根据现场环境调整传感器阈值。
- 参考 `关卡要求与判定报告.md` 的调参建议。
- 保证传送带通道无遮挡、供电稳定。

### 7.3 舵机抖动或角度不准
- 使用 `index.html` 的 PULSE 与 CALIB 功能进行标定。
- 逐步调整 `SERVOMIN/SERVOMAX`，避免一次跨度过大。

---

## 8. 推荐提交物（教学/验收）
- 运行录屏（控制页 + 游戏页 + 实物联动）
- 关卡通过日志截图
- `debug_log.json` 调试记录
- 硬件接线照片与最终阈值配置
