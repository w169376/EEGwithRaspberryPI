# PIEEG Code Wiki

## 目录
1. [项目概述](#1-项目概述)
2. [整体架构](#2-整体架构)
3. [目录结构与模块职责](#3-目录结构与模块职责)
4. [硬件接口层详解](#4-硬件接口层详解)
5. [数据采集层详解](#5-数据采集层详解)
6. [信号处理层详解](#6-信号处理层详解)
7. [GUI可视化层详解](#7-gui可视化层详解)
8. [机器人控制模块详解](#8-机器人控制模块详解)
9. [关键类与函数说明](#9-关键类与函数说明)
10. [依赖关系分析](#10-依赖关系分析)
11. [项目运行方式](#11-项目运行方式)
12. [编译与构建指南](#12-编译与构建指南)
13. [ADS1299寄存器配置说明](#13-ads1299寄存器配置说明)
14. [常见问题与注意事项](#14-常见问题与注意事项)

---

## 1. 项目概述

### 1.1 项目简介

**PIEEG** (Raspberry Pi Shield for EEG) 是一个开源的脑机接口（BCI）项目，旨在将树莓派（Raspberry Pi 3/4）转变为便携式脑电图（EEG）信号测量设备。项目通过 ADS1299 芯片（8通道24位高精度ADC）采集生物电信号，实现脑电波的实时读取、滤波、可视化和应用控制。

### 1.2 核心特性

| 特性 | 说明 |
|------|------|
| **采样率** | 250 Hz（ADS1299可配置） |
| **通道数** | 8 通道 EEG 信号采集 |
| **ADC精度** | 24位 Σ-Δ ADC |
| **通信接口** | SPI（主数据传输）+ GPIO（中断触发） |
| **实时显示** | matplotlib 实时波形可视化 |
| **信号处理** | 高通/低通/带通 Butterworth 滤波器 + FFT频域分析 |
| **应用场景** | 生物反馈、眨眼检测、机器人控制 |
| **开源协议** | GNU GPL v3 |

### 1.3 安全警告

> **⚠️ 安全第一**  
> 设备必须**仅通过电池供电（5V）**，必须与市电完全隔离。  
> 禁止通过USB或其他方式连接任何市电设备，包括显示器。  
> 显示器必须使用树莓派独立供电。

---

## 2. 整体架构

### 2.1 系统分层架构

```
┌─────────────────────────────────────────────────────┐
│                  应用层 (Application)                │
│  ┌──────────────┐  ┌────────────────────────────┐  │
│  │ 机器人控制    │  │    脑电生物反馈/其他应用    │  │
│  │ robot_control│  │                            │  │
│  └──────┬───────┘  └────────────┬───────────────┘  │
└─────────┼───────────────────────┼──────────────────┘
          │                       │
┌─────────▼───────────────────────▼──────────────────┐
│              信号处理层 (Signal Processing)          │
│  ┌────────────┐ ┌───────────┐ ┌──────────────────┐ │
│  │ 高通滤波   │ │ 低通滤波  │ │  FFT频域分析      │ │
│  │ Butterworth│ │ Butterworth│ │  numpy.fft       │ │
│  └─────┬──────┘ └─────┬─────┘ └────────┬─────────┘ │
└────────┼──────────────┼────────────────┼───────────┘
         │              │                │
┌────────▼──────────────▼────────────────▼───────────┐
│             GUI可视化层 (Visualization)              │
│  ┌───────────────────────────────────────────────┐  │
│  │   matplotlib 8通道实时波形 + 频谱显示           │  │
│  │   real_time.py / real_time_without_thread.py  │  │
│  └───────────────────────┬───────────────────────┘  │
└──────────────────────────┼──────────────────────────┘
                           │
┌──────────────────────────▼──────────────────────────┐
│           数据采集桥接层 (C-Python Bridge)           │
│  ┌───────────────────────────────────────────────┐  │
│  │  super_real_time_massive.so  (C共享库)         │  │
│  │  ctypes 调用  ←→  prepare() / real()           │  │
│  └───────────────────────┬───────────────────────┘  │
└──────────────────────────┼──────────────────────────┘
                           │
┌──────────────────────────▼──────────────────────────┐
│            硬件驱动层 (Hardware Driver)              │
│  ┌──────────────────┐  ┌─────────────────────────┐  │
│  │  c-periphery SPI │  │  c-periphery GPIO       │  │
│  │  /dev/spidev0.0  │  │  /dev/gpiochip0 pin26  │  │
│  └─────────┬────────┘  └────────────┬────────────┘  │
└────────────┼────────────────────────┼────────────────┘
             │                        │
┌────────────▼────────────────────────▼────────────────┐
│                 硬件层 (Hardware)                     │
│  ┌────────────────────────────────────────────────┐ │
│  │    树莓派 GPIO/SPI  ←→  PIEEG Shield (ADS1299) │ │
│  │    ←→ 电极 (10-20系统)                          │ │
│  └────────────────────────────────────────────────┘ │
└──────────────────────────────────────────────────────┘
```

### 2.2 数据流图

```
  ADS1299芯片
      │
      ▼ SPI传输 27字节/帧
  GPIO Pin26 下降沿中断 (DRDY信号)
      │
      ▼
  C语言底层采集循环
  (real_time_massive.h : real())
      │
      ▼ 2000样本缓冲 (8通道×250 = 2000)
  package_massive[] 数组
      │
      ▼ ctypes
  Python receive_data()
      │
      ▼ numpy.ndarray (sample_len, 8)
  data_array
      │
      ├────────────────────────────────┐
      ▼                                ▼
  带通滤波 (2-30Hz)              FFT频谱分析
  (butter_bandpass_filter)      (np.fft.fft)
      │                                │
      ▼                                ▼
  matplotlib实时绘图           频率分量幅度检测
                                │
                                ▼
                         阈值判断 → GPIO输出
                         (机器人控制)
```

---

## 3. 目录结构与模块职责

### 3.1 完整目录树

```
/workspace/
├── GUI/                              # 实时EEG可视化模块
│   ├── Makefile                      # 共享库编译脚本
│   ├── ReadMe.txt                    # GUI模块说明
│   ├── libperiphery.a                # c-periphery静态库（预编译）
│   ├── real_time.py                  # 【主脚本】多线程实时可视化
│   ├── real_time_without_thread.py   # 面向对象版无多线程可视化
│   ├── real_time_massive.c           # C共享库入口
│   ├── real_time_massive.h           # 【核心】C语言数据采集实现
│   └── super_real_time_massive.so    # 编译后的共享库（Python调用）
│
├── Robot_control/                    # 机器人控制应用模块
│   ├── README.md                     # 控制说明文档
│   ├── queue.py                      # 多进程/队列数据读取示例
│   ├── robot_control.py              # 【主脚本】通过眨眼控制机器人
│   ├── super_real_time_massive_sec.c # C共享库入口（sec版）
│   ├── super_real_time_massive_sec.h # C语言采集实现（通道配置不同）
│   ├── super_real_time_massive_sec.so# 编译后的共享库
│   └── Supplementary files/          # 配图和说明
│
├── processing/                       # 离线信号处理模块
│   ├── FFT.py                        # 【脚本】离线数据FFT分析
│   └── ReadMe.txt                    # 处理说明
│
├── dataset/                          # 示例数据集
│   ├── 1.Shorted_ Raw_Data.txt       # 短路噪声测试数据
│   ├── 2.Blinking_Chewing Raw_Data.txt# 眨眼/咀嚼伪迹数据
│   └── ReadMe.txt                    # 数据集说明
│
├── datasheet/                        # 芯片数据手册
│   ├── ads1299.pdf                   # ADS1299芯片手册
│   ├── LT3042.pdf                    # 正压LDO稳压器
│   ├── LT3094.pdf                    # 负压LDO稳压器
│   └── sp6661.pdf                    # 电荷泵芯片
│
├── electrical_scheme/                # 电路原理图
│   └── electrical scheme PIEEG.pdf   # PIEEG Shield电路设计图
│
├── gerber_files/                     # PCB生产文件
│   ├── BoardOutline.gbr              # 板框
│   ├── Top.gbr / Bottom.gbr          # 顶层/底层铜箔
│   ├── TopMask.gbr / BottomMask.gbr  # 阻焊层
│   ├── TopSilk.gbr / BottomSilk.gbr  # 丝印层
│   ├── Through.drl                   # 钻孔
│   └── ...                           # 其他Gerber层
│
├── Supplementary files/              # 文档配图和资源
│   └── (图像、BMP、说明文件)
│
├── service/                          # 服务相关说明
│
├── 1.1.Read_data.c                   # C语言基础数据采集（保存txt）
├── 1.2.Read_data.cpp                 # C++版本基础数据采集
├── 1.3.Read_data.py                  # Python纯spidev数据采集（慢速）
├── 2.Data_filter.py                  # 离线数据滤波脚本
├── 3.Soft_Read_and_save_linux        # Linux软件读取脚本（可执行）
├── compile.txt                       # C程序编译说明
├── pip.txt                           # Python依赖包完整列表
├── CONTRIBUTING.md                   # 贡献指南
├── license.txt                       # GNU GPL v3 协议全文
└── README.md                         # 项目主README
```

### 3.2 模块职责矩阵

| 模块 | 语言 | 核心职责 | 输出 | 关键文件 |
|------|------|----------|------|----------|
| **硬件驱动层** | C | SPI/GPIO寄存器操作 | 原始24位ADC数据 | `real_time_massive.h` |
| **基础数据采集** | C/C++ | 读取ADS1299保存到文件 | data.txt | `1.1.Read_data.c` |
| **高速采集桥接** | C+Python | 共享库高速采集供Python调用 | numpy数组 | `real_time_massive.h` + `.so` |
| **离线信号处理** | Python | 滤波+FFT分析+可视化 | 图像/图表 | `2.Data_filter.py`, `FFT.py` |
| **实时可视化GUI** | Python | 8通道实时波形显示 | matplotlib窗口 | `GUI/real_time.py` |
| **机器人控制应用** | Python | 眨眼检测→GPIO控制机器人 | GPIO引脚电平 | `Robot_control/robot_control.py` |

---

## 4. 硬件接口层详解

### 4.1 树莓派引脚连接 (SPI + GPIO)

| 物理引脚 | 功能 | 说明 |
|----------|------|------|
| **43** | +5V 电源 | 电池供电，严禁市电 |
| **44** | GND 接地 | 公共地 |
| **37** | MOSI | SPI主出从入 (GPIO10) |
| **34** | MISO | SPI主入从出 (GPIO9) |
| **35** | CLKL (SCLK) | SPI时钟 (GPIO11) |
| **36** | CS (片选) | SPI0 CE0 (GPIO8) |
| **37 (DRDY)** | GPIO Pin26 | ADS1299数据就绪中断（下降沿触发） |
| **31, 35** | GPIO输出 | 机器人控制LED/继电器（仅Robot_control） |

### 4.2 SPI通信参数

```
设备路径:    /dev/spidev0.0
模式:       Mode 1 (CPOL=0, CPHA=1) → 0x01
速率:       1,000,000 Hz (1 MHz)
位序:       MSB_FIRST (高位在前)
位宽:       8 bits per word
```

### 4.3 GPIO中断机制

ADS1299 的 **DRDY** (Data Ready) 引脚连接到树莓派 GPIO Pin26。每当一组新的EEG数据转换完成时，DRDY引脚产生**下降沿**，通知处理器通过SPI读取27字节数据帧。

- **触发方式**: `GPIO_EDGE_FALLING`
- **超时**: 1000ms
- **事件轮询**: `gpio_poll(gpio_in, timeout_ms)`

---

## 5. 数据采集层详解

### 5.1 ADS1299 数据帧格式

每个DRDY中断触发一次SPI传输，读取 **27字节**：

| 字节位置 | 内容 | 说明 |
|----------|------|------|
| 0 | 状态字 | 0xC0 (192) = 有效帧标识 |
| 1-3 | 通道1 | 3字节 (24位) 有符号整数，补码格式 |
| 4-6 | 通道2 | 同上 |
| 7-9 | 通道3 | 同上 |
| 10-12 | 通道4 | 同上 |
| 13-15 | 通道5 | 同上 |
| 16-18 | 通道6 | 同上 |
| 19-21 | 通道7 | 同上 |
| 22-24 | 通道8 | 同上 |
| (预留) | — | 实际代码循环到i<9，offset最大24 |

### 5.2 24位有符号整数转换

```c
// 24位补码 → 32位有符号整数转换
uint32_t voltage = (buf[offset] << 16) | (buf[offset+1] << 8) | buf[offset+2];

// 负数判断（最高位为1时）
uint32_t voltage_test = voltage | 0x7FFFFF;  // 符号扩展测试
if (voltage_test == 0xFFFFFF) {
    // 负数：取反加一（或 16777214 - voltage）
    voltage = 16777214 - voltage;
}
```

### 5.3 物理单位换算

```
电压(μV) = 0.27 × voltage_raw

推导：
  参考电压 VREF = 4.5V
  满量程 = 2^24 - 1 = 16777215
  1 LSB = 4.5V / 16777215 ≈ 0.268 μV
  取近似系数 0.27，结果单位为 μV
```

Python版公式：
```python
result = 1000000 * 4.5 * (voltage_after_convert / 16777215)
# 即 μV = 4,500,000 × (raw / 2^24)
```

### 5.4 采集循环核心逻辑（C语言）

**位置**: [real_time_massive.h](file:///workspace/GUI/real_time_massive.h)

```c
// 初始化：prepare()
1. 打开 SPI 设备
2. 打开 GPIO Pin26（输入）
3. 配置 GPIO 下降沿中断
4. 配置 ADS1299 寄存器（通道增益、采样率等）
5. 发送 SDATAC → START 命令，启动连续采集

// 数据读取：real()
while (c < 2000) {
    gpio_poll() → 等待DRDY下降沿
    gpio_read_event() → 清除事件
    spi_transfer(27字节) → 读取数据帧
    if (buf[0] == 192) {  // 有效帧检查
        for (ch=1..8) {
            解析24位数据
            负数转换
            ×0.27 → μV
            存入 package_massive[c++]
        }
    }
}
返回 package_massive 指针
```

---

## 6. 信号处理层详解

### 6.1 Butterworth 滤波器家族

项目实现了三种数字滤波器，全部基于 `scipy.signal.butter`：

| 滤波器类型 | 函数名 | 用途 | 典型参数 |
|-----------|--------|------|----------|
| **高通 (High-pass)** | `butter_highpass_filter()` | 去除直流漂移、基线漂移 | cutoff=1-2Hz, order=3-5 |
| **低通 (Low-pass)** | `butter_lowpass_filter()` | 去除高频噪声、平滑 | cutoff=30-40Hz, order=3-4 |
| **带通 (Band-pass)** | `butter_bandpass_filter()` | EEG频段提取 | 2-30Hz (主要EEG频段) |

### 6.2 滤波器实现细节

**高通滤波器 (零相位滤波)**：
```python
def butter_highpass(cutoff, fs, order=3):
    nyq = 0.5 * fs                                    # 奈奎斯特频率
    normal_cutoff = cutoff / nyq                      # 归一化频率
    b, a = signal.butter(order, normal_cutoff, 
                         btype='high', analog=False)  # 设计滤波器
    return b, a

# 使用 filtfilt (零相位，不引入延迟)
y = signal.filtfilt(b, a, data)
```

**低通/带通滤波器 (因果滤波)**：
```python
# 使用 lfilter (因果，有相位延迟但计算快)
y = signal.lfilter(b, a, data)
```

### 6.3 滤波器参数对照表

| 脚本文件 | 高通频率 | 低通频率 | 采样率 | 滤波链 |
|----------|----------|----------|--------|--------|
| `2.Data_filter.py` | 1 Hz | 40 Hz | 250 | HP → LP（级联） |
| `GUI/real_time.py` | 2 Hz | 30 Hz | 250 | 带通 2-30Hz |
| `Robot_control/robot_control.py` | 1 Hz | 30 Hz | 250 | 带通 1-30Hz |
| `processing/FFT.py` | 1 Hz | 40 Hz | 250 | HP → LP（级联） |

### 6.4 FFT 频域分析

**位置**: [robot_control.py](file:///workspace/Robot_control/robot_control.py#L197-L202), [FFT.py](file:///workspace/processing/FFT.py#L65-L75)

```python
# 1. FFT变换 + 归一化
fourierTransform = np.fft.fft(data) / len(data)

# 2. 取正频率部分（去掉镜像）
fourierTransform = fourierTransform[range(int(len(data)/2))]

# 3. 频率轴计算
tpCount = len(data)
values = np.arange(int(tpCount/2))
timePeriod = tpCount / samplingFrequency   # = 1秒 (250/250)
frequencies = values / timePeriod          # 0 ~ 125 Hz

# 4. 幅度谱
amplitude_spectrum = abs(fourierTransform)
```

### 6.5 数据拼接滤波策略（关键优化）

为避免滤波器初始瞬态（edge artifact），实时处理时采用 **滑动窗口拼接**：

```
窗口N: [ 前一窗口后1000点 | 当前窗口1000点 ] → 总长度2000
              │
              ▼
        通过带通滤波器
              │
              ▼
     取中间 [1000:2000] 段作为有效输出
     
这样每次滤波结果避免了起始的边界效应。
```

实现见 [real_time.py](file:///workspace/GUI/real_time.py#L58-L74) `graph()` 函数。

---

## 7. GUI可视化层详解

### 7.1 两种实现对比

| 特性 | real_time.py（多线程版） | real_time_without_thread.py（OOP版） |
|------|--------------------------|--------------------------------------|
| **架构** | 全局变量 + 独立读取线程 | `GUI` 类封装 |
| **数据读取** | `threading.Thread` 后台采集 | 主线程直接调用 `_receive_data()` |
| **同步机制** | `data_was_received` 标志位翻转 | 循环阻塞读取 |
| **滤波器组织** | 独立函数 | 类静态方法/实例方法 |
| **适用场景** | 数据采集不阻塞绘图 | 代码结构清晰，易维护 |

### 7.2 GUI.py 类结构（OOP版本）

**位置**: [real_time_without_thread.py](file:///workspace/GUI/real_time_without_thread.py#L10-L138)

```python
class GUI:
    def __init__(self, path="./super_real_time_massive.so")
        │
        ├─ libc.prepare()          # 初始化C共享库
        ├─ data_for_shift_filter   # 拼接缓冲 8×[]
        ├─ _fps=250, _cutoff=2, _cutoffs=30
        └─ _fill_array=0           # 初始化计数器

    def _receive_data(self, sample_len)  # 从C库读 (N,8) 数组
    def _prepare_data(self, data_array, ch) # 单通道滤波
    def plot(self)                      # 主绘图循环

    # ---- 滤波器（静态方法/实例方法） ----
    @staticmethod _butter_highpass()
    @staticmethod _butter_lowpass()
    @staticmethod _butter_bandpass()
    _butter_highpass_filter()
    _butter_lowpass_filter()
    _butter_bandpass_filter()
```

### 7.3 实时绘图参数

```python
# 显示窗口配置
y_minus_graph = 500   # 垂直下偏移
y_plus_graph  = 500   # 垂直上偏移
x_minux_graph = 5000  # 水平左偏移（显示历史）
x_plus_graph  = 50    # 水平右偏移

# 画布布局
figure, (ax1...ax8) = plt.subplots(8, 1, sharex=True)
# 8个子图纵向堆叠，共享X轴（时间轴）
```

### 7.4 多线程同步机制

**位置**: [real_time.py](file:///workspace/GUI/real_time.py#L91-L103)

```python
# 线程1：持续采集数据
def read_data_thread():
    global data_was_received, data_array
    data_was_received = False
    while True:
        data_array = receive_data()
        data_was_received = not data_was_received  # 翻转标志

# 主线程：等待标志位变化再绘图
while True:
    if data_was_received_test == data_was_received:
        data_was_received_test = not data_was_received_test
        # 新数据到达，执行绘图...
```

---

## 8. 机器人控制模块详解

### 8.1 控制原理：眨眼频率检测

眨眼会在EEG信号（尤其额叶通道）中产生特定频率的伪迹。通过FFT分析提取**特定频段的幅度**并与阈值比较，实现离散控制：

```
EEG (通道1) → 带通滤波 1-30Hz → FFT → 频率分量幅度
                                              │
                    ┌─────────────────────────┼─────────────────────────┐
                    ▼                         ▼                         ▼
         频段 0-3 Hz (慢眨眼)        频段 3-5 Hz (快眨眼)        其他频率
         幅度 > blinking_value       幅度 > blinking_value       无动作
                    │                         │
                    ▼                         ▼
            GPIO35 = HIGH               GPIO31 = HIGH
            GPIO31 = LOW                GPIO35 = LOW
           (上LED/动作A)               (下LED/动作B)
```

### 8.2 可调参数

**位置**: [robot_control.py](file:///workspace/Robot_control/robot_control.py#L176-L177)

```python
blinking_value = 10    # 幅度阈值（需实验调整）
channel = 1            # 检测通道（当前用第2通道）
```

阈值调节建议：
- **过高**：检测不到眨眼
- **过低**：误触发频繁
- 建议从 5-15 开始逐步调整

### 8.3 GPIO输出映射

| GPIO 引脚 (BOARD编号) | 频率条件 | 触发含义 |
|----------------------|----------|----------|
| **Pin 35** | `max(fft[0:3]) > blinking_value` | 慢眨眼 (0-3Hz) → 前进/动作A |
| **Pin 31** | `max(fft[3:5]) > blinking_value` | 快眨眼 (3-5Hz) → 后退/动作B |

建议连接方式：
- GPIO → 三极管/继电器模块 → 玩具机器人遥控器按键
- GPIO → LED（指示用，调试阶段）

---

## 9. 关键类与函数说明

### 9.1 C语言核心函数

#### `void prepare()`
**文件**: [real_time_massive.h](file:///workspace/GUI/real_time_massive.h#L40-L71)

**功能**: 初始化SPI/GPIO接口，配置ADS1299全部寄存器，启动连续采集

**流程**:
1. `spi = spi_new()` → SPI句柄创建
2. `spi_open_advanced(spi, "/dev/spidev0.0", ...)` → 1MHz, Mode1
3. GPIO Pin26 输入 + 下降沿中断
4. 16个寄存器写入配置（通道、增益、参考电压等）
5. `send_command(0x10)` SDATAC → 停止连续读取
6. `send_command(0x08)` START → 启动转换

---

#### `int* real()`
**文件**: [real_time_massive.h](file:///workspace/GUI/real_time_massive.h#L75-L121)

**功能**: 采集一批EEG数据（2000个样本×8通道=16000点，扁平化存储）

**返回**: `int*` 指向 `package_massive[2000]` 静态数组  
**循环次数**: 最多 20000 次 DRDY 轮询（有超时保护）

**数据格式**:
```
索引顺序: [ch1_s0, ch2_s0, ..., ch8_s0, ch1_s1, ch2_s1, ..., ch8_s1, ...]
即每8个连续元素为同一采样时刻的8通道值。
Python端 reshape → (sample_len, 8)
```

---

#### `void write_reg(uint8_t reg_address, uint8_t val_hex)`
**文件**: [real_time_massive.h](file:///workspace/GUI/real_time_massive.h#L26-L31)

**功能**: 向ADS1299指定寄存器写入单字节

**SPI帧格式** (3字节):
```
[0x40 | addr, 0x00, value]
  │
  └─ 最高两位置01 = 写寄存器命令
```

---

#### `void send_command(uint8_t command)`
**文件**: [real_time_massive.h](file:///workspace/GUI/real_time_massive.h#L33-L38)

**功能**: 发送ADS1299单字节命令字

| 命令字 | 含义 |
|--------|------|
| 0x02 | WAKEUP |
| 0x06 | RESET |
| 0x08 | START |
| 0x0A | STOP |
| 0x10 | RDATAC (连续读取模式) |
| 0x11 | SDATAC (停止连续读取) |
| 0x12 | RDATA (单次读取) |

---

### 9.2 Python 核心函数

#### `receive_data()`
**文件**: [real_time.py](file:///workspace/GUI/real_time.py#L16-L20)

```python
def receive_data():
    libc.real.restype = ndpointer(dtype=c_int, shape=(sample_len, 8))
    datas = libc.real()          # 调用C共享库
    data = datas.copy()          # 复制避免内存被下一次调用覆盖
    return data                  # shape: (1000, 8)
```

**注意**: `datas.copy()` 是必需的，因为C库返回的是静态缓冲区指针。

---

#### `butter_bandpass_filter(data, lowcut, highcut, fs, order=5)`
**文件**: [real_time.py](file:///workspace/GUI/real_time.py#L53-L56)

**参数**:
- `data`: 一维信号数组
- `lowcut=2` / `highcut=30`: 带通截止频率 (Hz)
- `fs=250`: 采样率
- `order=5`: 滤波器阶数

**返回**: 滤波后的一维数组

---

#### `graph(ch)` → 单通道处理流水线
**文件**: [real_time.py](file:///workspace/GUI/real_time.py#L58-L74)

```
输入: 通道号 ch (0-7)
  │
  ├─ data_array[:, [ch]] → 提取单列
  ├─ flatten() → 一维数组 (1000点)
  ├─ 与前一窗口拼接 → 2000点
  ├─ butter_bandpass_filter() → 带通滤波
  ├─ 取 [1000:2000] → 去掉滤波器初始瞬态
  └─ 更新 data_for_shift_filter[ch] 缓存
输出: 滤波后的 1000 点数据
```

---

#### `class GUI` (面向对象封装)
**文件**: [real_time_without_thread.py](file:///workspace/GUI/real_time_without_thread.py#L10-L138)

| 方法 | 类型 | 功能 |
|------|------|------|
| `__init__(path)` | 实例 | 加载.so库，初始化缓冲 |
| `_receive_data(n)` | 私有 | 读取 (N,8) 数组 |
| `_prepare_data(arr, ch)` | 私有 | 拼接+滤波+取中段 |
| `plot()` | 公开 | 主绘图无限循环 |

---

### 9.3 机器人控制关键函数

#### `graph(ch, a)` — 滑动窗口8段拼接
**文件**: [robot_control.py](file:///workspace/Robot_control/robot_control.py#L39-L124)

独特设计：将连续8次采集的250样本拼接成长度2000的窗口，每次滑动一段：
```
a=0: [d1 d2 d3 d4 d5 d6 d7 d0]
a=1: [d2 d3 d4 d5 d6 d7 d0 d1]
...
这样滤波器始终有充分的"历史上下文"。
```

#### FFT幅度阈值判断（核心控制逻辑）
**文件**: [robot_control.py](file:///workspace/Robot_control/robot_control.py#L214-L222)

```python
# 慢眨眼 → GPIO35 输出
if blinking_value < max(abs(fourierTransform[0:3])):
    GPIO.output(35, True)   # 前进/动作A
    GPIO.output(31, False)

# 快眨眼 → GPIO31 输出
if blinking_value < max(abs(fourierTransform[3:5])):
    GPIO.output(35, False)
    GPIO.output(31, True)    # 后退/动作B
```

---

## 10. 依赖关系分析

### 10.1 外部依赖库（Python）

核心依赖（必须安装）：

| 库名 | 版本 | 用途 | 导入位置 |
|------|------|------|----------|
| **numpy** | 1.21.3 | 数组运算、FFT、reshape | 全部Python脚本 |
| **scipy** | 1.7.1 | `signal.butter`, `signal.filtfilt/lfilter` | 滤波脚本 |
| **matplotlib** | 3.0.2 | 实时波形、频谱绘图 | GUI、FFT脚本 |
| **pandas** | 1.3.4 | CSV/TXT数据读取、DataFrame | `2.Data_filter.py`, `robot_control.py` |
| **spidev** | 3.4 | Python SPI接口（慢速版） | `1.3.Read_data.py` |
| **RPi.GPIO** | 0.7.0 | 树莓派GPIO控制（中断+输出） | `1.3.Read_data.py`, `robot_control.py` |
| **ctypes** | (stdlib) | 调用C共享库 .so | GUI & 机器人控制 |
| **threading** | (stdlib) | 后台数据采集线程 | GUI多线程版 |

进阶可选（脑电高级分析）：

| 库名 | 版本 | 用途 |
|------|------|------|
| **brainflow** | 5.5.0 | 通用BCI数据获取框架 |
| **mne** | 0.23.4 | 专业EEG/MEG分析 |
| **neurokit2** | 0.1.4.1 | 神经信号处理工具箱 |
| **pyqtgraph** | 0.12.2 | 高性能实时绘图替代matplotlib |

完整依赖列表见 [pip.txt](file:///workspace/pip.txt)。

---

### 10.2 外部依赖库（C/C++）

| 库 | 来源 | 用途 | 编译产物 |
|----|------|------|----------|
| **c-periphery** | https://github.com/vsergeev/c-periphery | 跨平台Linux SPI/GPIO用户态库 | `libperiphery.a` |

编译方式：
```bash
$ git clone https://github.com/vsergeev/c-periphery
$ cd c-periphery && mkdir build && cd build
$ cmake .. && make
# 产物: libperiphery.a
```

---

### 10.3 文件间依赖关系图

```
1.1.Read_data.c ─┐
                  ├─  #include "spi.h" + "gpio.h" (c-periphery)
1.2.Read_data.cpp┘

real_time_massive.h ─┐
                      ├─ libperiphery.a ──► super_real_time_massive.so
real_time_massive.c ──┘                        │
                                               ▼
robot_control.py  ── ctypes.CDLL(.so) ───► prepare()/real()
real_time.py ────── ctypes.CDLL(.so) ───► prepare()/real()
queue.py ────────── ctypes.CDLL(.so) ───► prepare()/real()
real_time_without_thread.py ─────────────► 同上

1.3.Read_data.py ── spidev.SpiDev()
                 └─ RPi.GPIO (DRDY中断)

2.Data_filter.py ─┬─ pandas.read_csv()
                  ├─ scipy.signal.butter/filtfilt
                  └─ matplotlib.pyplot

processing/FFT.py ─┬─ scipy.signal 滤波
                   └─ numpy.fft.fft
```

---

## 11. 项目运行方式

### 11.1 前置条件检查清单

- [ ] **硬件**: 树莓派 3B+ 或 4B
- [ ] **Shield**: PIEEG 扩展板正确插入
- [ ] **供电**: 5V 电池组（非USB/非市电！）
- [ ] **电极**: 按国际10-20系统贴好电极
- [ ] **隔离**: 显示器由树莓派独立供电，无任何市电连接
- [ ] **OS**: Raspberry Pi OS (32/64位均可)
- [ ] **权限**: SPI设备和GPIO设备可访问（`/dev/spidev0.0`, `/dev/gpiochip0`）
- [ ] **SPI启用**: `sudo raspi-config` → Interface Options → SPI → Enable

### 11.2 Python环境准备

```bash
# 1. 安装系统依赖
sudo apt update
sudo apt install -y python3-numpy python3-scipy python3-matplotlib \
                    python3-pandas python3-spidev python3-rpi.gpio

# 2. 或使用pip安装（推荐虚拟环境）
pip3 install numpy==1.21.3 scipy==1.7.1 matplotlib==3.0.2 \
               pandas==1.3.4 spidev==3.4 RPi.GPIO==0.7.0

# 3. 验证SPI和GPIO
ls -l /dev/spidev0.0
ls -l /dev/gpiochip0
```

### 11.3 快速开始（三种典型用法）

#### ✅ 用法1：基础数据采集到文件

```bash
# 编译
gcc -I/path/to/c-periphery/src 1.1.Read_data.c \
    /path/to/c-periphery/build/libperiphery.a -o Read_data

# 运行（生成data.txt）
./Read_data
```

#### ✅ 用法2：8通道实时波形显示

```bash
cd /workspace/GUI

# 1. 确认共享库已编译（或重新编译）
# 见 第12节 编译指南

# 2. 运行多线程版实时GUI
python3 real_time.py

# 或运行OOP版（无需线程，代码清晰）
python3 real_time_without_thread.py
```

预期输出：8个子图堆叠的matplotlib窗口，波形实时滚动更新。

#### ✅ 用法3：眨眼控制机器人/LED

```bash
cd /workspace/Robot_control

# 1. 连接LED/继电器到GPIO Pin31和Pin35
#    Pin31(BOARD)=BCM GPIO6, Pin35(BOARD)=BCM GPIO19

# 2. 调整参数（可选）：
#    - blinking_value 阈值
#    - 频率范围 fourierTransform[0:3] / [3:5]

# 3. 运行
python3 robot_control.py
```

操作方法：
- 慢节奏眨眼 (~1-3Hz) → Pin35 输出 HIGH
- 快节奏眨眼 (~3-5Hz) → Pin31 输出 HIGH
- 同时观察屏幕：上图是时域波形，下图是FFT频谱

---

## 12. 编译与构建指南

### 12.1 编译 c-periphery 静态库

```bash
cd ~
git clone https://github.com/vsergeev/c-periphery.git
cd c-periphery
mkdir build && cd build
cmake ..
make -j4

# 确认产物
ls -la libperiphery.a
```

### 12.2 编译 GUI 共享库 (super_real_time_massive.so)

```bash
cd /workspace/GUI

# 方法A：使用Makefile（需修改路径）
# 编辑 Makefile 修改 c-periphery 路径后：
make time.so

# 方法B：直接gcc命令（推荐）
gcc -shared -fPIC \
    -I/home/pi/c-periphery/src \
    real_time_massive.c \
    /home/pi/c-periphery/build/libperiphery.a \
    -o super_real_time_massive.so

# 参数说明:
#   -shared     生成共享库
#   -fPIC       位置无关代码（必须）
#   -I <path>   c-periphery头文件路径 (spi.h, gpio.h)
```

### 12.3 编译 Robot_control 共享库

```bash
cd /workspace/Robot_control

gcc -shared -fPIC \
    -I/home/pi/c-periphery/src \
    super_real_time_massive_sec.c \
    /home/pi/c-periphery/build/libperiphery.a \
    -o super_real_time_massive_sec.so
```

### 12.4 编译独立采集程序

```bash
# C版本
gcc -I/home/pi/c-periphery/src \
    /workspace/1.1.Read_data.c \
    /home/pi/c-periphery/build/libperiphery.a \
    -o 1.1.Read_data

# C++版本
g++ -I/home/pi/c-periphery/src \
    /workspace/1.2.Read_data.cpp \
    /home/pi/c-periphery/build/libperiphery.a \
    -o 1.2.Read_data
```

### 12.5 常见编译错误

| 错误 | 原因 | 解决 |
|------|------|------|
| `spi.h: No such file` | `-I` 路径不对 | 检查 c-periphery/src 实际路径 |
| `undefined reference to spi_*` | 没链接 libperiphery.a | 把 .a 文件加入编译命令 |
| `libperiphery.a: ... recompile with -fPIC` | 静态库不是PIC | 用cmake重新编译c-periphery |
| `cannot open shared object file` | Python找不到.so | 用绝对路径或cd到.so目录运行 |

---

## 13. ADS1299寄存器配置说明

以下是 `prepare()` / `write_reg()` 序列中的寄存器配置。  
完整寄存器说明请参考 [datasheet/ads1299.pdf](file:///workspace/datasheet/ads1299.pdf)。

### 13.1 配置对照表（GUI版 real_time_massive.h）

| 寄存器地址 | 写入值 | 名称 | 含义 |
|-----------|--------|------|------|
| 0x14 | 0x80 | GPIO | GPIO4输出高（LED指示） |
| 0x05 | 0x00 | CH1SET | 通道1: 正常电极输入, 增益1× |
| 0x06 | 0x01 | CH2SET | 通道2: 输入短路 (增益测试) |
| 0x07 | 0x01 | CH3SET | 通道3: 输入短路 |
| 0x08 | 0x01 | CH4SET | 通道4: 输入短路 |
| 0x09 | 0x01 | CH5SET | 通道5: 输入短路 |
| 0x0A | 0x01 | CH6SET | 通道6: 输入短路 |
| 0x0B | 0x01 | CH7SET | 通道7: 输入短路 |
| 0x0C | 0x01 | CH8SET | 通道8: 输入短路 |
| 0x0D | 0xFF | BIAS_SENSN | 所有通道负端接入BIAS |
| 0x0E | 0x00 | BIAS_SENSP | 无正端接入BIAS |
| 0x15 | 0x20 | MISC1 | SRB1连接到所有通道负端 |
| 0x01 | 0x96 | CONFIG1 | 采样率 250 SPS, Daisy-chain关 |
| 0x02 | 0xD4 | CONFIG2 | 测试信号关闭, PDB_REFBUF开 |
| 0x03 | 0xE0 | CONFIG3 | BIAS参考=AVDD/2, BIAS测量开 |

### 13.2 CONFIG1 采样率解码 (0x96)

二进制: `1 0 0 1 0 1 1 0`
```
Bit7  = 1    (DAISY_EN: 菊花链关闭)
Bit6  = 0    (CLK_EN: 内部时钟)
Bit5  = 0    (保留)
Bit4  = 1
Bit3  = 0
Bit2  = 1    ↓
Bit1  = 1    ↓ 0b110 = 250 SPS
Bit0  = 0    ↓
```

其他采样率码：
- 0b000 = 16k SPS
- 0b001 = 8k SPS
- 0b010 = 4k SPS
- 0b011 = 2k SPS
- 0b100 = 1k SPS
- 0b101 = 500 SPS
- **0b110 = 250 SPS** ✓
- 0b111 = 250 SPS

### 13.3 CHnSET 通道设置 (0x00 vs 0x01)

二进制格式：`[PD1] [GAIN2 GAIN1 GAIN0] [SRB2] [MUX2 MUX1 MUX0]`

| 值 | PD | GAIN | MUX | 含义 |
|----|----|------|-----|------|
| 0x00 | 0(开) | 000(1×) | 000(正常电极) | 通道1：正常采集 |
| 0x01 | 0(开) | 000(1×) | 001(输入短路) | 通道2-8：短路到BIAS（噪声参考） |

> **注意**: Robot_control 版 super_real_time_massive_sec.h 中 **所有8通道均为 0x00（正常输入）**。

---

## 14. 常见问题与注意事项

### 14.1 性能相关

| 现象 | 原因 | 建议 |
|------|------|------|
| Python采集丢帧/延迟高 | Python GIL + spidev 慢 | 必须用C库 + ctypes方案 |
| matplotlib绘图卡顿 | 绘图是CPU瓶颈 | 减小采样窗口、改用pyqtgraph |
| 实时波形"跳跃" | 缓冲填充不足 | `fill_array` 前8帧为初始化，正常 |
| FFT频率分辨率不足 | 窗口太短 | 拼接更多样本（目前是8×250=2000点） |

### 14.2 数据质量

| 现象 | 原因 | 建议 |
|------|------|------|
| 50Hz工频干扰大 | 未隔离/接地差 | 确认电池供电，穿绝缘鞋 |
| 基线漂移严重 | 电极接触差/高通截止太低 | 提高HPF到2Hz，检查电极膏 |
| 全是噪声无信号 | 通道未接/配置错误 | 用通道1输入短路(0x01)做噪声基线 |
| 眨眼检测不准 | 阈值不对/通道选错 | 调blinking_value，用额叶通道(FP1/FP2) |

### 14.3 安全合规

- 绝对禁止在市电环境使用！必须全电池隔离
- 电极不要放置在心脏附近或有伤口的区域
- 使用前确认所有导线和屏蔽层无破损
- 长时间使用时注意皮肤过敏情况

### 14.4 扩展开发建议

1. **替换绘图库**：matplotlib → pyqtgraph 或 pyqt + OpenGL
2. **增加事件标记**：在数据数组中加 trigger 通道
3. **保存数据流**：将 `data_array` 追加写入 HDF5 (PyTables)
4. **更多BCI范式**：参考 brainflow / MNE + neurokit2 实现
   - P300 视觉诱发电位
   - SSVEP 稳态视觉诱发电位
   - 运动想象 (C3/C4 通道 ERD/ERS)
5. **无线传输**：通过 pylsl (Lab Streaming Layer) 实时流输出

---

## 附录：快速参考表

### ADS1299 常用命令字节

| 代码 | 命令 | 说明 |
|------|------|------|
| 0x02 | WAKEUP | 从待机唤醒 |
| 0x04 | STANDBY | 进入待机 |
| 0x06 | RESET | 复位寄存器 |
| 0x08 | START | 启动转换 |
| 0x0A | STOP | 停止转换 |
| 0x10 | RDATAC | 连续读取模式 |
| 0x11 | SDATAC | 停止连续读取 |
| 0x12 | RDATA | 单次读取数据 |
| 0x20+addr | RREG | 读寄存器 (0x2n + n寄存器数) |
| 0x40+addr | WREG | 写寄存器 |

### 电压换算速查

| 原始值 (hex) | 换算后 (μV) | 含义 |
|--------------|-------------|------|
| 0x7FFFFF | ~4,500,000 μV | 正向满量程 |
| 0x000001 | ~0.27 μV | +1 LSB |
| 0x000000 | 0 μV | 零点 |
| 0xFFFFFF | -0.27 μV | -1 LSB |
| 0x800000 | ~-4,500,000 μV | 负向满量程 |

---

*文档生成时间: 2026-07-30*  
*基于仓库: PIEEG (Raspberry Pi EEG Shield) - GNU GPL v3*
