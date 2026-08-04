# Remote Three-Axis Robotic Arm Control System

[中文说明](./README_zh.md)

A full closed-loop robotic arm project built around three coordinated parts:

- `qt-host`: Qt/QML upper computer for joystick, coordinate, and mode control
- `linux-controller`: Linux-side UDP bridge, kinematics, state management, and protocol conversion
- `stm32-firmware`: STM32F103 execution side for servo driving, command parsing, and angle feedback

This repository focuses on the complete control chain from operator input to arm execution and feedback return. It does not include a vision algorithm module, but the Linux side keeps an experimental serial command hook for face-tracking style control inputs.

## Highlights

- Full pipeline from Qt upper computer to Linux controller to STM32 actuator
- Supports joystick mode, coordinate mode, stop control, and mode switching
- Linux side performs inverse kinematics, state maintenance, and protocol translation
- STM32 side drives 6 servos with smooth motion control and UART DMA reception
- Feedback loop returns actual joint angles to the upper computer for status display
- Includes Qt/QML UI, Linux C++, and STM32 embedded firmware in one repository

## System Architecture

```mermaid
flowchart LR
    A["Qt/QML Host<br/>Joystick / Coordinate / Mode"] -->|UDP: J / M / MODE / STOP| B["Linux Controller<br/>State + Kinematics + Routing"]
    B -->|UART: #A / #AVR / #QALL| C["STM32F103 Firmware<br/>Servo Execution + Feedback"]
    C -->|UART: #RA| B
    B -->|UDP: S / VS| A
```

## Repository Layout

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

## Component Overview

### 1. Qt Host

The Qt/QML application is the operator-facing control end.

- Sends joystick commands in the form `J,lx,ly,rx,ry,s1,s2`
- Sends coordinate commands in the form `M,x,y,z,att,a5,a6,time`
- Sends mode switch commands such as `MODE,0`, `MODE,1`, `MODE,2`
- Receives angle feedback and virtual state messages over UDP
- Displays joint angles and arm pose through QML pages and custom controls

### 2. Linux Controller

The Linux controller is the core coordinator.

- Receives UDP commands from the Qt host
- Parses joystick and Cartesian movement instructions
- Performs inverse kinematics and state updates
- Converts high-level commands into STM32 serial protocol frames
- Queries servo angles from STM32 and forwards state back to the host
- Keeps a virtual state channel for predicted pose display

### 3. STM32 Firmware

The MCU firmware is the execution end.

- Parses `#A`, `#AVR`, `#S`, `#Q`, and `#QALL` serial commands
- Controls 6 servos through PWM
- Supports smooth angle transitions and continuous style servo updates
- Uses UART DMA reception for command handling
- Returns angle feedback in the format `#RA,a1,a2,a3,a4,a5,a6`

## Protocol Summary

### Qt Host -> Linux Controller

- `J,lx,ly,rx,ry,s1,s2`
  - Joystick mode command
- `M,x,y,z,att,a5,a6,time`
  - Cartesian move command
- `MODE,0`
  - Joystick mode
- `MODE,1`
  - Coordinate mode
- `MODE,2`
  - Serial-input tracking mode hook
- `STOP`
  - Emergency stop command from host side

### Linux Controller -> STM32

- `#AVR,a1,a2,a3,a4,a5,a6,time`
  - Servo angle command for continuous update style motion
- `#A,a1,a2,a3,a4,a5,a6,time`
  - Servo angle command for direct joint positioning
- `#QALL`
  - Query all current servo angles

### STM32 -> Linux Controller

- `#RA,a1,a2,a3,a4,a5,a6`
  - Full joint angle feedback

### Linux Controller -> Qt Host

- `S,t1,t2,t3,t4,a5,a6`
  - Actual joint angle status
- `VS,t1,t2,t3,t4,a5,a6,...`
  - Virtual or predicted state feedback

## Build Guide

### Linux Controller

Requirements:

- CMake 3.16+
- A Linux-compatible C++17 toolchain
- POSIX serial and socket environment

Build:

```bash
cd linux-controller
cmake -S . -B build
cmake --build build
```

### Qt Host

Requirements:

- Qt 6
- CMake 3.16+
- Qt modules: `Quick`, `QuickControls2`, `Network`

Build:

```bash
cd qt-host
cmake -S . -B build
cmake --build build
```

### STM32 Firmware

Options:

- Open `stm32-firmware/dd.ioc` with STM32CubeIDE or STM32CubeMX-based workflow
- Open `stm32-firmware/MDK-ARM/dd.uvprojx` with Keil MDK-ARM
- Use the provided CMake project if `arm-none-eabi-*` tools are available in `PATH`

Example CMake build:

```bash
cd stm32-firmware
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

## Default Networking Notes

- Linux controller UDP listen port: `10086`
- Linux controller default feedback port: `12345`
- Qt host default send port: `10086`
- Qt host default receive port: `12345`

Before running across devices, update the IP addresses in:

- `linux-controller/main.cpp`
- `qt-host/backend.h`

## Notes

- The repository keeps the original project split by deployment role rather than merging everything into one executable.
- `stm32-firmware/Core/Startup/startup_stm32f103c8tx.s` is mirrored from the included MDK startup file for repository completeness under the same STM32F103xB target family.
- Build output folders are intentionally ignored so the repository stays focused on source code and configuration.
