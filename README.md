
# QFOC - 磁场定向控制（FOC）核心库

![GitHub release](https://img.shields.io/github/v/release/yrylxr99/QFOC)
![GitHub stars](https://img.shields.io/github/stars/yrylxr99/QFOC?style=social)
![License](https://img.shields.io/badge/license-MIT-blue)

> 一个轻量级、模块化、易移植的磁场定向控制（FOC）库，
> 提供独立的核心算法、统一的硬件移植接口以及完整的 STM32 案例工程。

## ? 目录

- [项目简介](#-项目简介)
- [核心特性](#-核心特性)
- [系统架构](#-系统架构)
- [目录结构](#-目录结构)

## ? 项目简介

QFOC 是一个采用 C 语言开发的无刷电机 FOC 控制库，
支持开环 SVPWM、闭环电流控制和闭环速度控制。

项目采用分层架构设计，将核心控制算法与底层硬件驱动分离，
通过统一的 MotorPort 接口实现硬件适配，
便于开发者进行 FOC 学习、二次开发及跨 MCU 平台移植。

## ? 核心特性

- **轻量化设计**：核心算法采用 C 语言实现，无需依赖第三方电机控制库。
- **开环控制**：支持开环 SVPWM、电角频率调节及启动预定位。
- **电流闭环**：支持 D/Q 轴 PI 控制、抗积分饱和及电压矢量限幅。
- **速度闭环**：支持分段 PI 参数插值、自适应测速窗口及快速扰动响应。
- **硬件解耦**：通过 MotorPort 统一管理 PWM、编码器和电流采样接口。
- **实时调试**：支持双缓冲、数据降采样及 UART DMA 传输，兼容 VOFA+ JustFloat 协议。
- **完整案例**：提供基于 STM32F405 和 HAL 库的 Keil 案例工程。

## ?? 系统架构

QFOC 采用分层架构设计，主要由应用层、电机控制层、
核心算法层和硬件移植层组成，并提供独立的调试模块。

### 1. 软件架构

```mermaid
flowchart TB

    subgraph APP["应用层 · Application"]
        USER["用户应用<br/>初始化 / 启停 / 目标设置"]
    end

    subgraph CONTROL["电机控制层 · Motor Control"]
        MOTOR["motor<br/>电机管理与控制调度"]
        SPEED["speed_controller<br/>速度估算与速度闭环"]
    end

    subgraph CORE["核心算法层 · FOC Core"]
        FOC["foc_controller<br/>D/Q 轴电流闭环"]
        MATH["foc_math<br/>Clarke / Park / PI / SVPWM"]
        CONFIG["foc_config.h<br/>公共参数配置"]
    end

    subgraph PORT["硬件移植层 · Hardware Port"]
        MOTORPORT["motor_port<br/>统一硬件接口"]
    end

    subgraph DRIVER["底层驱动 · Drivers"]
        ENCODER["as5600<br/>磁编码器"]
        CURRENT["current_sense<br/>电流采样"]
        PWM["TIM / PWM<br/>三相 PWM 输出"]
    end

    subgraph DEBUG["调试模块 · Debug"]
        QDEBUG["qdebug<br/>数据采集 / 双缓冲"]
        UART["UART DMA / VOFA+"]
        QDEBUG --> UART
    end

    USER --> MOTOR
    USER --> SPEED

    SPEED -->|"机械角度"| MOTOR
    SPEED -->|"Id / Iq 参考值"| FOC

    MOTOR -->|"电流与电角度"| FOC
    MOTOR -->|"SVPWM 计算"| MATH
    FOC -->|"数学运算"| MATH

    CONFIG -.-> MOTOR
    CONFIG -.-> FOC
    CONFIG -.-> MATH

    MOTOR -->|"统一硬件接口"| MOTORPORT

    MOTORPORT --> ENCODER
    MOTORPORT --> CURRENT
    MOTORPORT --> PWM

    MOTOR -.->|"调试数据"| QDEBUG
    ENCODER -.->|"角度更新通知"| MOTORPORT
    CURRENT -.->|"ADC 完成后调度"| MOTOR

    classDef app fill:#475569,stroke:#334155,color:#fff
    classDef control fill:#2563eb,stroke:#1d4ed8,color:#fff
    classDef core fill:#0d9488,stroke:#0f766e,color:#fff
    classDef port fill:#d97706,stroke:#b45309,color:#fff
    classDef driver fill:#64748b,stroke:#475569,color:#fff
    classDef debug fill:#7c3aed,stroke:#6d28d9,color:#fff

    class USER app
    class MOTOR,SPEED control
    class FOC,MATH,CONFIG core
    class MOTORPORT port
    class ENCODER,CURRENT,PWM driver
    class QDEBUG,UART debug
```

### 2. 模块说明

| 模块 | 所属层级 | 主要功能 |
| :--- | :--- | :--- |
| `motor` | 电机控制层 | 电机启停、转子对齐、角度处理、开环控制及闭环调度 |
| `speed_controller` | 电机控制层 | 速度估算、分段 PI、自适应测速及 Iq 参考值生成 |
| `foc_controller` | 核心算法层 | D/Q 轴电流闭环、抗积分饱和及电压矢量限幅 |
| `foc_math` | 核心算法层 | Clarke、Park、反 Park、PI 及 SVPWM 运算 |
| `foc_config.h` | 公共配置 | 电机极对数、相序方向、电流环周期及对齐参数 |
| `motor_port` | 硬件移植层 | PWM 输出、编码器角度读取、电流读取及延时接口 |
| `as5600` | 底层驱动 | 磁编码器角度采集及更新通知 |
| `current_sense` | 底层驱动 | ADC DMA 采样、零偏校准及相电流计算 |
| `qdebug` | 调试模块 | 数据采集、降采样、双缓冲及 UART DMA 传输 |

### 3. 控制流程

QFOC 采用速度外环与电流内环组成的串级闭环控制结构。

当前案例工程采用以下控制周期配置：

| 控制任务 | 更新频率 | 更新周期 |
| :--- | :---: | :---: |
| PWM / 电流环 | 20 kHz | 50 μs |
| 速度环 | 1 kHz | 1 ms |

```mermaid
flowchart TD

    TARGET["目标机械速度 ω_ref"] --> SPEED["速度 PI 控制器<br/>1 kHz"]

    SPEED --> IQREF["Iq_ref<br/>Id_ref = 0"]

    IQREF --> CURRENT["D/Q 轴电流 PI 控制器<br/>20 kHz"]

    CURRENT --> VDQ["Vd / Vq"]
    VDQ --> LIMIT["电压矢量限幅"]
    LIMIT --> INVPARK["反 Park 变换"]
    INVPARK --> SVPWM["SVPWM"]
    SVPWM --> PWM["三相 PWM"]
    PWM --> MOTOR["无刷电机"]

    MOTOR --> ADC["相电流采样"]
    ADC --> CLARKE["Clarke 变换"]
    CLARKE --> PARK["Park 变换"]
    PARK -->|"Id / Iq 反馈"| CURRENT

    MOTOR --> ENCODER["磁编码器"]
    ENCODER --> ANGLE["机械角度处理"]

    ANGLE --> ESTIMATE["速度估算"]
    ESTIMATE -->|"实际机械速度"| SPEED

    ANGLE --> ELECTRIC["电角度计算"]
    ELECTRIC --> PARK
    ELECTRIC --> INVPARK
```

### 4. 硬件移植设计

QFOC 通过 `motor_port.h` 定义统一的硬件接口，
由 `motor_port.c` 完成具体硬件平台的适配。

核心控制模块通过 MotorPort 获取电机反馈及输出控制信号，
无需直接操作具体的 PWM、ADC 或编码器外设。

```mermaid
flowchart TD

    CORE["QFOC 核心控制模块"]

    CORE --> PORT["motor_port.h<br/>统一硬件接口"]

    PORT --> STM32["STM32"]
    PORT -.-> ESP32["ESP32"]
    PORT -.-> OTHER["其他 MCU"]

    STM32 --> HW1["PWM / ADC / Encoder"]
    ESP32 -.-> HW2["PWM / ADC / Encoder"]
    OTHER -.-> HW3["PWM / ADC / Encoder"]
```

当前提供 STM32F405 平台实现，其他 MCU 可通过实现对应的
MotorPort 接口进行适配。

移植时主要完成以下工作：

- 配置三相 PWM 输出及 ADC 同步触发。
- 实现编码器角度读取及更新通知。
- 实现相电流采样与零偏校准。
- 配置电流环和速度环的周期调度。
- 根据实际硬件修改 MotorPort 接口。
- 根据需要适配或关闭 QDebug 调试功能。

具体移植步骤将在后续硬件移植章节中详细说明。

## ? 目录结构

本项目采用 **核心算法 + 硬件移植层 + 案例工程** 的目录设计。

```text
QFOC/
├── src/                         # 核心控制与算法模块
│   ├── foc_config.h             # 电机及控制参数配置
│   ├── foc_math.c / .h          # FOC 数学算法及通用 PI
│   ├── foc_controller.c / .h    # D/Q 轴电流环控制器
│   ├── speed_controller.c / .h  # 速度环控制器
│   ├── motor.c / .h             # 电机管理与控制调度
│   └── qdebug.c / .h            # 实时数据调试模块
│
├── port/                        # 硬件抽象与移植层
│   ├── motor_port.c / .h        # 统一硬件接口及平台适配
│   └── STM32F405/               # STM32F405 平台驱动
│       ├── as5600.c / .h        # AS5600 磁编码器驱动
│       └── current_sense.c / .h # 相电流采样与零偏校准
│
├── example/                     # 案例工程
│   └── ST/stm32f405/            # STM32F405 Keil 案例工程
│       ├── App/                 # 应用层任务代码
│       ├── Board/               # 板级支持包
│       ├── Core/                # STM32CubeMX 外设初始化
│       ├── Drivers/             # HAL 库与 CMSIS
│       ├── Middlewares/         # FreeRTOS 内核源码
│       ├── MDK-ARM/             # Keil 工程文件
│       └── QFoc/                # QFOC 核心及移植层源码
│
├── .gitignore                   # Git 忽略配置
└── README.md                    # 项目说明文档
```

