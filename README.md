# 红色小球跟踪云台

视觉程序使用 OpenCV 从摄像头画面中识别红色小球，计算球心相对画面中心的偏移，并通过串口将偏移量发送给 STM32 云台控制板。

| 目录 | 内容 |
| --- | --- |
| [cv/](cv/) | Python 视觉程序，入口为 [main(2).py](cv/main%282%29.py)。 |
| [YunTai/](YunTai/) | STM32H723VGT6 云台固件，可用 Keil MDK 打开 [CtrBoard.uvprojx](YunTai/MDK-ARM/CtrBoard.uvprojx)。 |
| [3d打印件/mod/](3d打印件/mod/) | 底座和两根连杆的 STL 模型。 |

## 硬件组成

摄像头把画面送给视觉主机。主机通过 USB 虚拟串口（CDC）把小球的位置偏差发给控制板，控制板再通过 CAN 总线驱动两轴电机并读取位置反馈。

| 部件 | 数量 | 型号或用途 |
| --- | --- | --- |
| 摄像头 | 1 个 | 采集彩色画面，供 OpenCV 识别红色小球。项目未指定摄像头型号。 |
| 视觉主机 | 1 台 | 运行 Python 和 OpenCV，通过 USB 数据线连接控制板。 |
| 云台控制板 | 1 块 | 主控芯片为 STM32H723VGT6，固件工程名为 `CtrBoard`。 |
| 云台电机 | 2 台 | 固件按 DM4310 速度模式配置，共用 1 Mbit/s 经典 CAN 总线。X 轴电机 ID 为 `0x01`，反馈 ID 为 `0x11`。Y 轴电机 ID 为 `0x02`，反馈 ID 为 `0x12`。 |
| 3D 打印结构件 | 3 个模型 | 底座、连杆 1、连杆 2，对应的 STL 文件见 [结构件目录](3d打印件/mod/)。 |

工程还包含 BMI088 惯性传感器和 SPI 液晶屏驱动，当前跟踪程序未启用这两个外设。仓库未注明整机供电电压和额定电流。

## 运行视觉程序

在仓库根目录安装依赖，连接摄像头和控制板，再运行视觉脚本。默认使用摄像头 0 和串口 `COM6`。以下示例使用 `COM3`，可替换为控制板实际的 USB 虚拟串口。

```shell
python -m pip install opencv-python numpy pyserial
python "cv/main(2).py" --camera 0 --port COM3
```

只看摄像头画面可运行 `python "cv/main(2).py" --no-serial`。按 `q` 退出。

## 控制板如何处理数据

视觉程序发送形如 `(12,-5)` 的像素偏差。球离开画面或程序正常退出时发送 `(STOP)`。控制板收到停止指令，或连续 250 毫秒没有收到新的有效偏差时，将两轴速度指令置零。某一轴的位置反馈超时也会让该轴进入零速等待。

仓库中的 [CtrBoard.hex](YunTai/MDK-ARM/CtrBoard/CtrBoard.hex) 已使用 Keil Arm Compiler 6.19 从本版源码构建。自行修改固件后，请在 Keil 中重新构建 `CtrBoard` 目标。
