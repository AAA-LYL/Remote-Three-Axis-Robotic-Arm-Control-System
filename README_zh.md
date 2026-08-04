# 远程三轴机械臂控制系统

[English Version](./README.md)

这是一个完整的机械臂闭环控制项目，包含以下三部分：

- `qt-host`：Qt/QML 上位机，负责摇杆控制、坐标控制、模式切换和状态显示
- `linux-controller`：Linux 控制端，负责 UDP 通信、状态维护、逆运动学计算和协议转发
- `stm32-firmware`：STM32F103 执行端，负责舵机驱动、串口命令解析和平滑控制反馈

整个项目覆盖了“上位机发指令 -> Linux 解算与转发 -> MCU 执行 -> 状态回传”的完整链路。仓库中不包含视觉识别算法本体，但 Linux 侧保留了串口输入式跟踪控制接口，方便后续继续扩展。

## 项目亮点

- 完整实现 Qt 上位机、Linux 控制器、STM32 执行端三层协同
- 支持摇杆控制、坐标控制、急停控制和模式切换
- Linux 端负责逆运动学、机械臂状态维护和通信协议转换
- STM32 端实现 6 路舵机 PWM 控制、串口 DMA 接收和平滑运动
- 具备角度回读与状态回传能力，形成闭环控制
- 上位机界面、姿态解算、执行端固件全部在同一仓库中整理保存

## 系统架构

```mermaid
flowchart LR
    A["Qt/QML 上位机<br/>摇杆 / 坐标 / 模式控制"] -->|UDP: J / M / MODE / STOP| B["Linux 控制器<br/>状态管理 + 运动学解算 + 转发"]
    B -->|UART: #A / #AVR / #QALL| C["STM32F103 执行端<br/>舵机控制 + 反馈"]
    C -->|UART: #RA| B
    B -->|UDP: S / VS| A
```

## 仓库结构

```text
Remote-Three-Axis-Robotic-Arm-Control-System/
├─ linux-controller/
│  ├─ main.cpp
│  ├─ arm_controller.cpp/.h
│  ├─ Inverse_motion_alg.cpp/.h
│  ├─ robot_servo.cpp/.h
│  ├─ trajectory_planner.cpp/.h
│  ├─ uart_controller.cpp/.h
│  ├─ uart_manager.cpp/.h
│  ├─ udp_socket.cpp/.h
│  ├─ msg_queue.h
│  └─ CMakeLists.txt
├─ qt-host/
│  ├─ backend.cpp/.h
│  ├─ udp.cpp/.h
│  ├─ main.cpp
│  ├─ *.qml
│  ├─ qml.qrc
│  └─ CMakeLists.txt
├─ stm32-firmware/
│  ├─ BSP/
│  ├─ Core/
│  ├─ Drivers/
│  ├─ MDK-ARM/
│  ├─ dd.ioc
│  ├─ CMakeLists.txt
│  └─ STM32F103C8TX_FLASH.ld
├─ README.md
├─ README_zh.md
└─ .gitignore
```

## 模块说明

### 1. Qt 上位机

Qt/QML 部分是操作入口，主要职责包括：

- 发送摇杆控制命令 `J,lx,ly,rx,ry,s1,s2`
- 发送坐标控制命令 `M,x,y,z,att,a5,a6,time`
- 发送模式切换命令 `MODE,0`、`MODE,1`、`MODE,2`
- 通过 UDP 接收机械臂实际角度和虚拟姿态信息
- 使用 QML 页面展示关节角度、末端状态和交互控件

### 2. Linux 控制器

Linux 端是整个系统的中间协调层，主要职责包括：

- 接收上位机 UDP 指令
- 解析摇杆模式和坐标模式控制数据
- 执行逆运动学和机械臂状态更新
- 将高层控制命令转换为 STM32 串口协议
- 查询 MCU 当前舵机角度并回传给上位机
- 维护虚拟姿态输出，用于上位机侧的预测显示

### 3. STM32 执行端

STM32 固件负责最终执行，主要职责包括：

- 解析 `#A`、`#AVR`、`#S`、`#Q`、`#QALL` 等串口指令
- 完成 6 路舵机 PWM 控制
- 实现舵机平滑插值和连续控制
- 通过 UART DMA 提升串口接收效率
- 通过 `#RA,a1,a2,a3,a4,a5,a6` 返回当前关节角度

## 通信协议概览

### 上位机 -> Linux

- `J,lx,ly,rx,ry,s1,s2`
  - 摇杆控制命令
- `M,x,y,z,att,a5,a6,time`
  - 笛卡尔坐标控制命令
- `MODE,0`
  - 切换到摇杆模式
- `MODE,1`
  - 切换到坐标模式
- `MODE,2`
  - 切换到串口输入式跟踪模式
- `STOP`
  - 急停命令

### Linux -> STM32

- `#AVR,a1,a2,a3,a4,a5,a6,time`
  - 连续式关节控制命令
- `#A,a1,a2,a3,a4,a5,a6,time`
  - 关节角度定位命令
- `#QALL`
  - 查询全部舵机角度

### STM32 -> Linux

- `#RA,a1,a2,a3,a4,a5,a6`
  - 全部关节角度反馈

### Linux -> 上位机

- `S,t1,t2,t3,t4,a5,a6`
  - 实际关节状态
- `VS,t1,t2,t3,t4,a5,a6,...`
  - 虚拟姿态或预测状态

## 构建方式

### Linux 控制器

环境要求：

- CMake 3.16 及以上
- 支持 C++17 的 Linux 编译环境
- POSIX 串口与 Socket 运行环境

编译方式：

```bash
cd linux-controller
cmake -S . -B build
cmake --build build
```

### Qt 上位机

环境要求：

- Qt 6
- CMake 3.16 及以上
- Qt 模块：`Quick`、`QuickControls2`、`Network`

编译方式：

```bash
cd qt-host
cmake -S . -B build
cmake --build build
```

### STM32 固件

可选方式：

- 使用 `stm32-firmware/dd.ioc` 通过 STM32CubeIDE 或 CubeMX 工程方式打开
- 使用 `stm32-firmware/MDK-ARM/dd.uvprojx` 通过 Keil MDK-ARM 打开
- 如果本机已配置 `arm-none-eabi-*` 工具链，也可以直接使用仓库中的 CMake 工程

示例：

```bash
cd stm32-firmware
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

## 默认网络配置

- Linux 控制器监听端口：`10086`
- Linux 控制器默认回传端口：`12345`
- Qt 上位机默认发送端口：`10086`
- Qt 上位机默认接收端口：`12345`

实际部署前建议根据你的局域网环境修改以下文件中的默认 IP：

- `linux-controller/main.cpp`
- `qt-host/backend.h`

## 说明

- 仓库按实际部署角色拆分目录，便于理解整个系统链路。
- `stm32-firmware/Core/Startup/startup_stm32f103c8tx.s` 由于原始路径权限限制，当前仓库使用了同一 `STM32F103xB` 目标族下的 MDK 启动文件镜像，便于完整保存工程结构。
- 构建输出和中间文件均已加入忽略规则，提交时更适合作为源码仓库使用。
