# 红色小球跟踪云台

视觉程序使用 OpenCV 从摄像头画面中识别红色小球，计算球心相对画面中心的偏移，并通过串口将偏移量发送给 STM32 云台控制板。

| 目录 | 内容 |
| --- | --- |
| [cv/](cv/) | Python 视觉程序，入口为 [main(2).py](cv/main%282%29.py)。 |
| [YunTai/](YunTai/) | STM32H723VGT6 云台固件，可用 Keil MDK 打开 [CtrBoard.uvprojx](YunTai/MDK-ARM/CtrBoard.uvprojx)。 |
| [3d打印件/mod/](3d打印件/mod/) | 底座和两根连杆的 STL 模型。 |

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
