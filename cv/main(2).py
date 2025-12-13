"""
红色小球跟踪程序
使用OpenCV进行图像处理，通过卡尔曼滤波器预测小球位置，
并通过串口发送误差值用于控制云台跟踪小球
"""
# 导入所需的库
# cv2: OpenCV库，用于图像处理
# numpy: 数值计算库，用于矩阵运算
# serial: 串口通信库
# time: 时间处理库
import cv2
import numpy as np
import serial
import time


class RedBallTracker:
    """
    红色小球跟踪器类
    负责检测红色小球、使用卡尔曼滤波器预测位置、计算误差等
    """
    def __init__(self):
        """初始化函数，设置卡尔曼滤波器参数和颜色范围"""
        # 初始化卡尔曼滤波器，状态向量4维(位置x,y和速度vx,vy)，观测向量2维(位置x,y)
        self.kalman = cv2.KalmanFilter(4, 2)
        # 测量矩阵H，将4维状态映射到2维观测
        self.kalman.measurementMatrix = np.array([[1, 0, 0, 0],
                                                 [0, 1, 0, 0]], np.float32)
        # 状态转移矩阵F，描述状态如何随时间变化
        self.kalman.transitionMatrix = np.array([[1, 0, 1, 0],
                                                [0, 1, 0, 1],
                                                [0, 0, 1, 0],
                                                [0, 0, 0, 1]], np.float32)
        # 过程噪声协方差矩阵Q，描述模型不确定性
        self.kalman.processNoiseCov = np.array([[1, 0, 0, 0],
                                               [0, 1, 0, 0],
                                               [0, 0, 1, 0],
                                               [0, 0, 0, 1]], np.float32) * 0.03
        
        # 红色小球的HSV颜色范围
        # 红色在HSV颜色空间中分布在两端，需要定义两个范围
        self.lower_red1 = np.array([0, 120, 70], dtype=np.uint8)    # 红色低阈值范围1
        self.upper_red1 = np.array([10, 255, 255], dtype=np.uint8)  # 红色高阈值范围1
        self.lower_red2 = np.array([170, 120, 70], dtype=np.uint8)  # 红色低阈值范围2
        self.upper_red2 = np.array([180, 255, 255], dtype=np.uint8) # 红色高阈值范围2
        
        # 存储预测位置和测量位置
        self.predicted_position = None  # 卡尔曼滤波器预测的位置
        self.measured_position = None   # 实际检测到的位置
        self.contour_size = 30  # 默认轮廓大小
        self.contour_area = 0.0   # 实际轮廓面积，初始化为浮点数
        
        # 误差值，表示小球中心与图像中心的偏差
        self.error_x = 0  # X轴误差
        self.error_y = 0  # Y轴误差
        
        # 图像中心坐标
        self.image_center = None  # 图像中心点坐标
        
    def find_red_ball(self, frame):
        """
        在图像中寻找红色小球
        参数: frame - 输入的图像帧
        返回: 小球中心坐标和轮廓
        """
        # 转换为HSV颜色空间，便于颜色检测
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        
        # 创建红色掩码，使用两个范围检测红色
        mask1 = cv2.inRange(hsv, self.lower_red1, self.upper_red1)  # 红色范围1的掩码
        mask2 = cv2.inRange(hsv, self.lower_red2, self.upper_red2)  # 红色范围2的掩码
        mask = cv2.bitwise_or(mask1, mask2)  # 合并两个掩码
        
        # 形态学操作去除噪声
        kernel = np.ones((5, 5), np.uint8)           # 定义5x5的结构元素
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)   # 开运算去除小噪声点
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)  # 闭运算填充小孔洞
        
        # 寻找轮廓
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        # 如果找到轮廓
        if len(contours) > 0:
            # 找到最大的轮廓(认为是红色小球)
            largest_contour = max(contours, key=cv2.contourArea)
            
            # 计算轮廓的质心(中心点)和面积
            M = cv2.moments(largest_contour)
            if M["m00"] != 0:  # 防止除零错误
                cx = int(M["m10"] / M["m00"])  # 计算质心x坐标
                cy = int(M["m01"] / M["m00"])  # 计算质心y坐标
                area = cv2.contourArea(largest_contour)  # 计算轮廓面积
                return (cx, cy), largest_contour, area  # 返回中心坐标、轮廓和面积
        
        return None, None, 0  # 未找到小球时返回None和0面积
    
    def update_kalman_filter(self, measured_pos):
        """
        更新卡尔曼滤波器
        参数: measured_pos - 测量到的小球位置
        """
        # 如果检测到小球位置
        if measured_pos is not None:
            # 构造测量值向量
            measurement = np.array([[np.float32(measured_pos[0])],
                                   [np.float32(measured_pos[1])]])
            
            # 预测下一步状态
            prediction = self.kalman.predict()
            
            # 使用测量值更新卡尔曼滤波器
            self.kalman.correct(measurement)
            
            # 存储测量位置和预测位置
            self.measured_position = (int(measurement[0][0]), int(measurement[1][0]))
            self.predicted_position = (int(prediction[0][0]), int(prediction[1][0]))
        else:
            # 如果没有检测到小球，只进行预测
            prediction = self.kalman.predict()
            self.predicted_position = (int(prediction[0][0]), int(prediction[1][0]))
            self.measured_position = None  # 测量位置设为None
    
    def draw_positions(self, frame):
        """
        在图像上绘制检测和预测的位置
        参数: frame - 图像帧
        """
        height, width = frame.shape[:2]
        
        # 如果有测量位置，绘制四角实线框（绿色）
        if self.measured_position is not None:
            x, y = self.measured_position
            # 根据轮廓面积动态调整框大小
            box_size = max(15, min(50, int(self.contour_area / 100)))  # 限制在15-50像素之间
            # 绘制四角的实线框
            # 左上角
            cv2.line(frame, (x - box_size, y - box_size), (x - box_size + box_size//2, y - box_size), (0, 255, 0), 1)
            cv2.line(frame, (x - box_size, y - box_size), (x - box_size, y - box_size + box_size//2), (0, 255, 0), 1)
            # 右上角
            cv2.line(frame, (x + box_size, y - box_size), (x + box_size - box_size//2, y - box_size), (0, 255, 0), 1)
            cv2.line(frame, (x + box_size, y - box_size), (x + box_size, y - box_size + box_size//2), (0, 255, 0), 1)
            # 左下角
            cv2.line(frame, (x - box_size, y + box_size), (x - box_size + box_size//2, y + box_size), (0, 255, 0), 1)
            cv2.line(frame, (x - box_size, y + box_size), (x - box_size, y + box_size - box_size//2), (0, 255, 0), 1)
            # 右下角
            cv2.line(frame, (x + box_size, y + box_size), (x + box_size - box_size//2, y + box_size), (0, 255, 0), 1)
            cv2.line(frame, (x + box_size, y + box_size), (x + box_size, y + box_size - box_size//2), (0, 255, 0), 1)
            
            # 添加文字标注测量位置
            cv2.putText(frame, f"Measured: {self.measured_position}", 
                       (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        
        # 如果有预测位置，绘制四角实线框（蓝色）
        if self.predicted_position is not None:
            x, y = self.predicted_position
            # 使用与测量框相同的大小或基于预测的估计大小
            box_size = max(15, min(50, int(self.contour_area / 100)))  # 限制在15-50像素之间
            # 绘制四角的实线框
            # 左上角
            cv2.line(frame, (x - box_size, y - box_size), (x - box_size + box_size//2, y - box_size), (255, 0, 0), 1)
            cv2.line(frame, (x - box_size, y - box_size), (x - box_size, y - box_size + box_size//2), (255, 0, 0), 1)
            # 右上角
            cv2.line(frame, (x + box_size, y - box_size), (x + box_size - box_size//2, y - box_size), (255, 0, 0), 1)
            cv2.line(frame, (x + box_size, y - box_size), (x + box_size, y - box_size + box_size//2), (255, 0, 0), 1)
            # 左下角
            cv2.line(frame, (x - box_size, y + box_size), (x - box_size + box_size//2, y + box_size), (255, 0, 0), 1)
            cv2.line(frame, (x - box_size, y + box_size), (x - box_size, y + box_size - box_size//2), (255, 0, 0), 1)
            # 右下角
            cv2.line(frame, (x + box_size, y + box_size), (x + box_size - box_size//2, y + box_size), (255, 0, 0), 1)
            cv2.line(frame, (x + box_size, y + box_size), (x + box_size, y + box_size - box_size//2), (255, 0, 0), 1)
            
            # 添加文字标注预测位置
            cv2.putText(frame, f"Predicted: {self.predicted_position}", 
                       (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2)
    
    def calculate_error(self, frame_shape):
        """
        计算红球中心与图像中心的误差
        参数: frame_shape - 图像尺寸
        返回: 误差值元组
        """
        # 如果图像中心未计算，则计算图像中心
        if self.image_center is None:
            # 获取图像高度和宽度
            height, width = frame_shape[:2]
            # 计算图像中心点坐标
            self.image_center = (width // 2, height // 2)
        
        # 如果检测到小球位置，计算误差
        if self.measured_position is not None:
            # 计算X轴误差(小球x坐标 - 图像中心x坐标)
            self.error_x = self.measured_position[0] - self.image_center[0]
            # 计算Y轴误差(小球y坐标 - 图像中心y坐标)
            self.error_y = self.measured_position[1] - self.image_center[1]
            return (self.error_x, self.error_y)  # 返回误差值
        else:
            # 未检测到小球时，误差设为0
            self.error_x = 0
            self.error_y = 0
            return None  # 返回None表示无误差值
    
    def draw_center_line(self, frame):
        """
        绘制连接红球中心与图像中心的线
        参数: frame - 图像帧
        """
        height, width = frame.shape[:2]
        center_x, center_y = width // 2, height // 2
        cross_size = 20  # 十字线长度
        gap_size = 5     # 中心空隙大小
        
        # 绘制十字线（红色）
        # 左边短线
        cv2.line(frame, (center_x - cross_size, center_y), (center_x - gap_size, center_y), (0, 0, 255), 1)
        # 右边短线
        cv2.line(frame, (center_x + gap_size, center_y), (center_x + cross_size, center_y), (0, 0, 255), 1)
        # 上边短线
        cv2.line(frame, (center_x, center_y - cross_size), (center_x, center_y - gap_size), (0, 0, 255), 1)
        # 下边短线
        cv2.line(frame, (center_x, center_y + gap_size), (center_x, center_y + cross_size), (0, 0, 255), 1)
        
        # 绘制中心点（红色小点）
        cv2.circle(frame, (center_x, center_y), 2, (0, 0, 255), -1)
        
        # 如果检测到小球且已计算图像中心
        if self.measured_position is not None and self.image_center is not None:
            # 绘制连接线（黄色线段）
            cv2.line(frame, self.image_center, self.measured_position, (0, 255, 255), 2)
            
            # 显示误差信息
            cv2.putText(frame, f"Error: ({self.error_x}, {self.error_y})", 
                       (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    
    def print_positions(self):
        """
        打印位置坐标和误差
        """
        # 如果检测到小球位置，打印相关信息
        if self.measured_position is not None:
            print(f"检测到小球位置: {self.measured_position}")  # 打印检测位置
            print(f"误差值: ({self.error_x}, {self.error_y})")  # 打印误差值
        # 如果有预测位置，打印预测位置
        if self.predicted_position is not None:
            print(f"预测小球位置: {self.predicted_position}")   # 打印预测位置
        print("-" * 40)  # 打印分隔线


def uart_send(uart,bullseye, error_x, error_y):
    """
    通过串口发送误差值
    参数: 
        bullseye - 小球位置
        error_x - X轴误差
        error_y - Y轴误差
    """
    # x, y = bullseye  # 解包小球位置坐标
    # # 构造数据包(注释掉的原代码)
    # # data = struct.pack(">BHHB", 0xFE, x, y, 0xFD)
    # # 构造包含误差值的字符串并编码为字节
    # data = (f"({error_x},{error_y})").encode('utf-8')
    # print(f"发送数据: {data.decode('utf-8')}")  # 打印发送的数据
    # uart.write(data)  # 发送数据到串口(注释掉)
    if bullseye is not None:
        x,y = bullseye
        data = (f"({error_x},{error_y})").encode('utf-8')
        print(f"发送数据: {data.decode('utf-8')}")
        uart.write(data)

def calculate_fps(prev_time):
    """
    计算帧率
    参数: prev_time - 上一帧的时间戳
    返回: 帧率和当前时间戳
    """
    current_time = time.time()  # 获取当前时间戳
    fps = 1 / (current_time - prev_time)  # 计算帧率
    return fps, current_time  # 返回帧率和当前时间

def draw_fps(frame, fps):
    """
    在图像上绘制帧率
    参数: 
        frame - 图像帧
        fps - 帧率值
    """
    # 在图像上添加帧率文字
    cv2.putText(frame, f"FPS: {fps:.1f}", 
               (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

def main(quality='超清'):
    """主函数，程序入口点
    参数: quality - 图像质量，可选值: '原画', '超清', '高清'"""
    # 创建跟踪器实例
    tracker = RedBallTracker()
    
    # 打开摄像头设备(默认设备0)
    cap = cv2.VideoCapture(0)
    
    # 根据选择的画质设置分辨率
    if quality == '原画':
        # 原画质量：保持默认分辨率
        pass
    elif quality == '超清':
        # 超清质量：1280x720
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    elif quality == '高清':
        # 高清质量：640x480
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    
    # 检查摄像头是否成功打开
    if not cap.isOpened():
        print("无法打开摄像头")  # 打印错误信息
        return  # 退出程序
    
    # 初始化串口（注释掉，需要时取消注释并设置正确的串口号）
    try:
        uart = serial.Serial('COM6', 115200, timeout=1)  # 根据实际情况修改串口号
        print("串口初始化成功")
    except Exception as e:
        print(f"串口初始化失败: {e}")
        uart = None
    
    print("开始检测红色小球...")  # 打印程序启动信息
    print("按 'q' 键退出")      # 打印退出提示
   
    # 帧率计算相关变量
    prev_time = time.time()  # 记录初始时间
    fps = 0                  # 初始化帧率
    
    # 主循环，持续处理视频帧
    while True:
        # 读取视频帧
        ret, frame = cap.read()
        # 检查是否成功读取帧
        if not ret:
            print("无法读取帧")  # 打印错误信息
            break            # 退出循环
        
        # 计算帧率
        fps, prev_time = calculate_fps(prev_time)
        
        # 寻找红色小球
        ball_pos, contour, area = tracker.find_red_ball(frame)  # 修改为解包3个值
        
        # 更新跟踪器的轮廓大小和面积
        if area > 0:
            tracker.contour_area = area
        
        # 更新卡尔曼滤波器
        tracker.update_kalman_filter(ball_pos)
        
        # 计算误差
        error = tracker.calculate_error(frame.shape)
        
        # 在图像上绘制位置和连接线
        tracker.draw_positions(frame)
        tracker.draw_center_line(frame)
        
        # 绘制帧率
        draw_fps(frame, fps)
        
        # 打印位置坐标和误差
        tracker.print_positions()
        uart_send(uart,ball_pos, tracker.error_x, tracker.error_y)
        # 如果检测到小球，发送串口数据
        # if ball_pos is not None and error is not None:
        #     uart_send(ball_pos, tracker.error_x, tracker.error_y)
        
        # # 如果检测到小球，绘制轮廓
        # if contour is not None:
        #     cv2.drawContours(frame, [contour], -1, (0, 255, 255), 2)  # 绘制黄色轮廓
        
        # 显示结果图像
        cv2.imshow('Red Ball Tracking', frame)
        
        # 按 'q' 键退出程序
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break  # 退出循环
    
    # 释放资源
    cap.release()              # 释放摄像头
    cv2.destroyAllWindows()    # 关闭所有OpenCV窗口
    # if uart is not None:
    #     uart.close()        # 关闭串口(注释掉)


# 程序入口点判断
if __name__ == '__main__':
    import sys
    
    # 获取命令行参数
    if len(sys.argv) > 1:
        quality = sys.argv[1]
        if quality not in ['原画', '超清', '高清']:
            print("图像质量参数错误，请选择: 原画、超清、高清")
            sys.exit(1)
    else:
        quality = '超清'  # 默认画质
    
    print(f"使用图像质量: {quality}")
    main(quality)  # 调用主函数