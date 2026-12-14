# 车载平衡滚球运动控制系统

An MSPM0G3507 vehicle tracks a line while balancing a ball. The chassis combines eight-channel reflectance sensing, dual wheel-speed PI loops and IMU-assisted turns. This release contains the chassis firmware and a full demonstration. The MaixCAM2 YOLOv8 tracker and a UART V2 decoder are included.

2026 年电子设计竞赛 H 题 · 福建赛区省级奖项 · MSPM0G3507 / C

小车沿引导线行驶，车载平衡杆需要在底盘加速、转向时维持小球位置。本仓库展示底盘侧固件和整车实跑，重点是循迹、轮速闭环以及 180° 弯道的进出控制。

[观看完整实跑视频 · 29 秒](media/demo.mp4) · [下载原视频](https://raw.githubusercontent.com/JCC460/MSPM0-BallCar/main/media/demo.mp4) · [查看固件](firmware/)

<p align="center"><img src="media/car.webp" width="61%" alt="小车、平衡杆与实车布线"> <img src="media/preview.gif" width="28%" alt="小车循迹动态预览"></p>

## MaixCAM2 · 钢球视觉跟踪

[YOLOv8 视觉源码](vision/main.py) · [UART V2 解码与自测](vision/decode.py)

在 MaixCAM2 的 MaixPy 环境中运行 main.py。将自己的钢球模型描述文件放在 /root/models/steel_ball/steel_ball.mud，并按描述文件提供对应模型。板端需要 psutil，模型权重未包含。仅在可信局域网使用 HTTP 预览。

相机按 640 × 480 配置，筛选画面中间三分之一区域的候选框。程序沿标定杆轴估算位置和速度，区分实测、短时预测及丢失状态。UART2 通过 B0 以 115200 波特率发送 20 字节小端帧。此接口与底盘灰度传感器的串口协议不同，接收端需单独匹配。

在电脑上运行 `python vision/decode.py` 可检查示例帧、校验和与错误帧。传入十六进制字符串可解析实测数据。状态 0 表示无有效测量，1 为跟踪，2 为短时预测。

## 从传感器到车轮

| 模块 | 实现 |
| --- | --- |
| [灰度采集](firmware/track_uart.c) | 通过 115200 波特率的 UART 接收 8 路灰度信号，解析有效帧并生成 8 位掩码。 |
| [循迹](firmware/track_control.c) | 根据传感器位置计算加权偏差，中心区使用 PD 纠偏，偏差较大时分档调整内外轮目标速度。丢线时参考上一次偏转方向，串口超时或编码器故障时停车。 |
| [双轮调速](firmware/speed_control.c) | 每 5 次 10 ms 定时中断更新一次速度。左右轮分别根据编码器反馈做 PI 调节，限制积分和 PWM 输出。 |
| [转弯与模式切换](firmware/lcd_test_main.c) | KEY3 模式启动时用 900 ms 将输出比例从 65% 提升到 100%。结合陀螺仪与灰度传感器判断出弯时机。 |

## 为什么不能只看转角

转到接近 180° 时，车体可能还在旋转，灰度阵列也可能还没有对准出弯直线。KEY3 同时检查累计转角在 178.5° 至 180.5°、角速度绝对值不超过 10°/s、黑线居中，连续 3 帧满足后才切回直行。以上是代码判定条件，实际轨迹误差需要另行测量。

## 工程说明

- [SysConfig 配置](firmware/empty.syscfg) 指定 MSPM0G3507、LQFP-64、MSPM0 SDK 2.02.00.05。可从 TI 的同器件 DriverLib 空工程导入源码，按板卡接线核对引脚。
- 整车入口为 [lcd_test_main.c](firmware/lcd_test_main.c)。排除 empty.c 和 magnet_test_main.c，避免重复定义 main。使用随附的 ti_msp_dl_config 文件或重新生成一份，避免同时编译两套配置。
- 原始备份不含完整 IDE 工程、平衡杆执行端控制工程和整车接线图。固件按源码提供，需按实际硬件复核编码器方向、驱动极性及参数。首次调试将车轮架空，断开负载。
- [ICM42688 驱动](firmware/icm42688.c) 与 [航向更新](firmware/gyro_turn.c) 可单独阅读。Fusion 系列文件来自 [x-io Technologies / Fusion](https://github.com/xioTechnologies/Fusion)，作者 Seb Madgwick。TI 配置和第三方源文件保留原声明。
