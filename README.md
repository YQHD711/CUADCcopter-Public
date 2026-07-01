# CUADCcopter

一个基于 C++ 的无人机任务执行项目，集成了 MAVLink 通信、相机采集、目标检测、目标追踪、视觉伺服和任务调度能力。项目面向 Windows + Visual Studio 环境，适合用于飞控联调、视觉识别投放和航点任务实验。

## 功能概览

- 支持通过 serial、tcp、udp 三种方式连接飞控
- 基于 MAVLink 与飞控进行状态读取、模式切换、航点上传和舵机控制
- 支持相机设备自动枚举与视频采集线程
- 支持多种检测后端（TensorRT / OpenCV DNN），通过统一接口接入
- 包含检测结果稳定排序、GPS 目标聚类追踪和视觉伺服控制逻辑
- 包含任务调度状态机：初始化、起飞、任务执行、返航
- 使用 YAML 文件统一管理通信、控制和模型配置

## 项目结构

- `main.cpp`：程序入口，初始化配置、通信、检测器、采集线程和主显示循环
- `MissionScheduler.*`：任务调度核心，负责航点任务、投放流程、追踪与状态切换
- `MotionController.*`：视觉伺服与速度控制
- `CaptureThread.*`：视频采集线程
- `FrameDispatcher.*`：图像帧分发
- `IDetector.h`：统一检测器接口
- `TensorRTDetector.h`：TensorRT 检测器接口声明
- `OpenCVDNNDetector.h`：OpenCV DNN 检测器接口声明
- `config_loader.*` / `ConfigManager.h`：配置加载与全局配置管理
- `config.yaml`：运行时配置文件
- `yolodecet/`：YOLO 推理与追踪类型定义
- `tracking/`：GPS 目标聚类、稳定检测追踪、线程安全管理
- `rtk/`：RTK 服务接口（NTRIP 客户端、RTCM 注入）

## 运行流程概述

程序启动后会按以下顺序运行：

1. 从 `config.yaml` 加载配置
2. 枚举摄像头与串口设备
3. 初始化 MAVLink 通信链路
4. 启动图像采集线程与检测线程
5. 启动任务调度器
6. 在主循环中显示图像并持续获取姿态信息

任务调度器当前包含以下典型流程：

- 等待初始化
- 上传任务航点并切换飞行模式
- 起飞
- 进入任务 1（目标识别 / 对准 / 投放）
- 进入任务 2 或结束
- 返回 / 停止调度

## 环境与依赖

根据当前工程文件，项目主要依赖包括：

- Microsoft Visual Studio Community 2026
- MSVC 工具集 `v145`
- C++20
- OpenCV 4.13.0（工程中链接 `opencv_world4130.lib`）
- TensorRT 10.x
- CUDA 12.x
- GeographicLib 2.4
- yaml-cpp
- MAVLink 头文件
- Windows 平台相机 / 串口相关环境

> 说明：工程文件中的依赖路径目前是本地绝对路径，迁移到其他机器时需要按实际环境重新配置包含目录、库目录和运行时 DLL。

## 构建方式

1. 使用 Visual Studio 打开 `CUADCcopter.vcxproj`
2. 选择 `x64` 配置进行构建
3. 确保以下依赖已正确配置：
   - OpenCV 头文件、库和 DLL
   - TensorRT 头文件和库
   - CUDA 头文件和库
   - GeographicLib 头文件、库和 DLL
   - yaml-cpp 与 MAVLink 头文件
   - `lib/` 目录中的模块 DLL 文件
4. 将模型文件、类别文件和运行时配置放在程序可执行目录附近
5. 编译并运行

## 配置说明

项目默认从根目录下的 `config.yaml` 读取配置，当前包含以下几类参数：

### 1. 通信配置

- `communication.transport`：可选 `serial`、`tcp`、`udp`
- `serial.port` / `serial.baud_rate`：串口连接参数
- `tcp.host` / `tcp.port`：TCP 连接参数
- `udp.host` / `udp.port`：UDP 连接参数

### 2. MAVLink 配置

- `mavlink.system_id`
- `mavlink.component_id`
- `mavlink.target_system`
- `mavlink.target_component`

### 3. 相机配置

- `camera.index`
- `camera.width`
- `camera.height`
- `camera.fps`

### 4. 控制参数

- `control.kp`
- `control.deadzone`
- `control.deadzone_big`
- `control.max_speed`
- `control.initial_heading`

### 5. 检测模型配置

- `yolo.backend`：支持 tensorrt 和 opencv_dnn 两种检测后端
- `yolo.model_path`
- `yolo.engine_path`
- `yolo.class_path`
- `yolo.use_gpu`

### 6. RTK 配置

- `rtk.enabled`：是否启用 RTK 差分修正
- `rtk.host` / `rtk.port`：NTRIP 服务器地址和端口
- `rtk.mountpoint`：挂载点
- `rtk.username` / `rtk.password`：认证凭据
- `rtk.min_satellites`：最小卫星数阈值
- `rtk.gps_accuracy_threshold`：GPS 精度阈值

## 当前代码特性说明

- 自动查找特定 VID/PID 的摄像头和串口设备
- 通过 `MissionScheduler` 执行航点上传、飞行模式切换和任务控制
- 在投放任务阶段结合 YOLO 检测、稳定排序和 OpenCV CSRT 追踪
- 使用视觉误差与高度误差进行分阶段控制
- 支持舵机 PWM 投放控制

## 使用注意事项

- 当前工程较依赖本地硬件环境，尤其是摄像头、飞控、串口和模型文件
- `MissionScheduler` 中存在控制参数和任务逻辑的硬编码，实际使用前建议结合场地与机型重新标定
- `initial_heading`、航点距离、投放超时等参数会直接影响任务行为
- 若使用 TensorRT，请确保引擎文件与 CUDA / TensorRT 版本匹配
- 若在新机器上构建，建议优先整理依赖路径与运行时 DLL 部署方式

