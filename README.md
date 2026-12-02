# QFOC - 磁场定向控制 (FOC) 核心库

![GitHub release (latest by date)](https://img.shields.io/github/v/release/yrylxr99/QFOC)
![GitHub stars](https://img.shields.io/github/stars/yrylxr99/QFOC?style=social)
![License](https://img.shields.io/badge/license-MIT-blue)

> 本项目是一个基于 STM32 的轻量级、易移植的磁场定向控制（FOC）算法库，包含完整的独立源码 (`src`) 和 Keil 案例工程 (`example`)。

## ? 目录
- [项目简介](#-项目简介)
- [核心特性](#-核心特性)
- [系统架构](#-系统架构)
- [目录结构](#-目录结构)
- [快速开始 (Keil 环境)](#-快速开始-keil-环境)
- [快速开始 (Keil 移植)](#-快速开始-keil-移植)
- [效果展示](#-效果展示)

## ? 项目简介
QFOC 旨在提供一套清晰、模块化的电机控制代码。通过将算法核心（`src`）与硬件底层及案例工程（`example`）分离，开发者可以轻松地将核心算法移植到不同的 MCU 平台上。

## ? 核心特性
- **独立的核心算法**：所有 FOC 算法（Clarke、Park、SVPWM、PID）均在 `src` 中，无硬件依赖。
- **完善的案例工程**：提供基于 STM32F405 和 HAL 库的完整 Keil 工程，开箱即用。
- **易于扩展**：模块化设计，方便添加无感观测器（如滑模观测器 SMO、磁链观测器等）。

## ? 系统架构

本项目采用分层架构设计，将纯算法逻辑与硬件底层彻底解耦。系统架构如下：

```mermaid
graph TD
    subgraph 应用层 (Application Layer)
        M[motor.c] 
        SC[speed_controller.c]
    end
    
    subgraph 算法层 (Algorithm Layer) - 纯C语言，无硬件依赖
        FC[foc_controller.c]
        FM[foc_math.c]
        CONF[foc_config.h]
    end
    
    subgraph 硬件抽象层 (HAL)
        MP[motor_port.c]
    end
    
    subgraph 驱动层 (Driver Layer)
        AS[as5600.c]
        CS[current_sense.c]
        HW[TIM / ADC / I2C / UART]
    end
    
    subgraph 调试层 (Debug Layer)
        QD[qdebug.c]
    end

    M -->|调用| FC
    SC -->|输出Iq目标| FC
    M -->|调用| FM
    FC -->|调用| FM
    FC -->|依赖宏| CONF
    SC -->|依赖宏| CONF
    
    M -->|调用| MP
    MP -->|读取角度| AS
    MP -->|读取电流| CS
    MP -->|驱动PWM| HW

```

## ? 目录结构

本项目采用 **“核心算法 + 硬件移植层 + 案例工程”** 的分离设计，主要目录如下：

```text
QFOC/
├── src/                        # ? 核心算法层（纯 C 语言，无硬件依赖，可直接复用）
│   ├── foc_config.h            # 系统参数配置（极对数、控制频率、对齐电压等）
│   ├── foc_math.c / .h         # 基础数学库（Clarke/Park 变换、SVPWM、通用 PI）
│   ├── foc_controller.c / .h   # 电流环控制器（含抗积分饱和与矢量限幅）
│   ├── speed_controller.c / .h # 速度环控制器（分段 PI 插值、自适应测速窗口）
│   ├── motor.c / .h            # 电机应用层状态机（对齐、开环、闭环调度）
│   └── qdebug.c / .h           # 调试模块（双缓冲 + UART DMA，兼容 VOFA+）
│
├── port/                       # ? 硬件抽象与移植层（更换 MCU 时修改此处）
│   ├── motor_port.c / .h       # 硬件接口桥接（封装 PWM 写入、电流读取、临界区保护）
│   └── STM32F405/              # 特定芯片平台的具体驱动实现
│       ├── as5600.c / .h       # AS5600 磁编码器 I2C/DMA 驱动
│       └── current_sense.c / .h# 相电流 ADC 采样与零漂校准
│
├── example/                    # 案例工程
│   └── ST/stm32f405/           # 基于 STM32F405 的完整 Keil 工程
│       ├── App/                # 应用层任务代码
│       ├── Board/              # 板级支持包（LED、按键、外设）
│       ├── Core/               # STM32CubeMX 生成的外设初始化与中断代码
│       ├── Drivers/            # ST 官方 HAL 库与 CMSIS (省略展开)
│       ├── Middlewares/        # FreeRTOS 内核源码 (省略展开)
│       ├── MDK-ARM/            # Keil 工程文件 (.uvprojx)
│       └── QFoc/               # 指向 src 和 port 源码的本地映射/拷贝
│
├── .gitignore                  # Git 忽略配置（过滤 Keil 编译中间文件）
└── README.md                   # 项目说明文档
```

