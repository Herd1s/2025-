# 红色小球跟踪云台

视觉程序使用 OpenCV 从摄像头画面中识别红色小球，计算球心相对画面中心的偏移，并通过串口将偏移量发送给 STM32 云台控制板。

| 目录 | 内容 |
| --- | --- |
| [cv/](cv/) | Python 视觉程序，入口为 [main(2).py](cv/main%282%29.py)。 |
| [YunTai/](YunTai/) | STM32H723VGT6 云台固件，可用 Keil MDK 打开 [CtrBoard.uvprojx](YunTai/MDK-ARM/CtrBoard.uvprojx)。 |
| [3d打印件/mod/](3d打印件/mod/) | 底座和两根连杆的 STL 模型。 |

## 运行视觉程序

连接摄像头和控制板，将脚本中的 `COM6` 改为控制板的实际串口，然后在仓库根目录运行以下命令。按 `q` 退出跟踪窗口。

```shell
python -m pip install opencv-python numpy pyserial
python "cv/main(2).py"
```
