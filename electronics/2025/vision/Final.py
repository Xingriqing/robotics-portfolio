import time, gc, math, os
from media.sensor import Sensor
from media.display import Display
from media.media import MediaManager
from machine import Pin, FPIOA, PWM, Timer, UART
import image

# ==================== 卡尔曼滤波配置（修复除零错误）====================
class KalmanFilter:
    def __init__(self):
        # 8维状态向量 [cx, cy, w, h, vx, vy, vw, vh]
        self.dim_state = 8
        self.dim_meas = 4

        # 静态模型状态矩阵
        self.A = [[1 if i==j else 0 for j in range(8)] for i in range(8)]

        # 观测矩阵（仅观测位置和尺寸）
        self.H = [
            [1, 0, 0, 0, 0, 0, 0, 0],
            [0, 1, 0, 0, 0, 0, 0, 0],
            [0, 0, 1, 0, 0, 0, 0, 0],
            [0, 0, 0, 1, 0, 0, 0, 0]
        ]

        # 初始协方差（位置不确定度低，速度不确定度高）
        self.P = [
            [10, 0, 0, 0, 0, 0, 0, 0],
            [0, 10, 0, 0, 0, 0, 0, 0],
            [0, 0, 10, 0, 0, 0, 0, 0],
            [0, 0, 0, 10, 0, 0, 0, 0],
            [0, 0, 0, 0, 100, 0, 0, 0],
            [0, 0, 0, 0, 0, 100, 0, 0],
            [0, 0, 0, 0, 0, 0, 50, 0],
            [0, 0, 0, 0, 0, 0, 0, 50]
        ]

        # 固定过程噪声
        self.Q = [[0.01 if i==j else 0 for j in range(8)] for i in range(8)]

        # 观测噪声（尺寸噪声较低）
        self.R = [
            [1, 0, 0, 0],
            [0, 1, 0, 0],
            [0, 0, 0.5, 0],
            [0, 0, 0, 0.5]
        ]

        self.x = [0] * self.dim_state

    def update(self, z):
        """卡尔曼更新（带除零保护）"""
        # 1. 计算卡尔曼增益（添加极小值防除零）
        epsilon = 1e-7  # 保护值
        Ht = [[self.H[j][i] for j in range(self.dim_meas)] for i in range(self.dim_state)]
        PHt = [[0]*self.dim_meas for _ in range(self.dim_state)]
        for i in range(self.dim_state):
            for j in range(self.dim_meas):
                for k in range(self.dim_state):
                    PHt[i][j] += self.P[i][k] * Ht[k][j]

        S = [[0]*self.dim_meas for _ in range(self.dim_meas)]
        for i in range(self.dim_meas):
            for j in range(self.dim_meas):
                for k in range(self.dim_state):
                    S[i][j] += self.H[i][k] * PHt[k][j]
                S[i][j] += self.R[i][j]

        K = [[0]*self.dim_meas for _ in range(self.dim_state)]
        for i in range(self.dim_state):
            for j in range(self.dim_meas):
                # 关键修复：添加epsilon防除零
                K[i][j] = PHt[i][j] / (S[j][j] + epsilon)

        # 2. 状态更新
        Hx = [0]*self.dim_meas
        for i in range(self.dim_meas):
            for j in range(self.dim_state):
                Hx[i] += self.H[i][j] * self.x[j]

        innovation = [z[i] - Hx[i] for i in range(self.dim_meas)]
        for i in range(self.dim_state):
            for j in range(self.dim_meas):
                self.x[i] += K[i][j] * innovation[j]

        # 3. 协方差更新
        I_minus_KH = [[-K[i][j] * self.H[j][k] for k in range(self.dim_state)]
                      for i in range(self.dim_state)]
        for i in range(self.dim_state):
            I_minus_KH[i][i] += 1

        new_P = [[0]*self.dim_state for _ in range(self.dim_state)]
        for i in range(self.dim_state):
            for j in range(self.dim_state):
                for k in range(self.dim_state):
                    new_P[i][j] += I_minus_KH[i][k] * self.P[k][j]

        self.P = new_P
        return self.x[:4]  # 仅返回位置和尺寸

    def init_with_rect(self, cx, cy, w, h):
        """初始化时确保宽高>0"""
        self.x = [cx, cy, max(w, 1), max(h, 1), 0, 0, 0, 0]

# ==================== 白色矩形检测器类 ====================
class WhiteRectangleDetector:
    # 类常量 - 优化帧率配置
    DETECT_WIDTH, DETECT_HEIGHT = 320, 240
    MIN_AREA = 1500       # 最小面积（根据实际目标调整）
    MAX_AREA = 28000       # 最大面积
    BINARY_THRESH_LOW = 100   # 白色检测低阈值
    BINARY_THRESH_HIGH = 200  # 白色检测高阈值
    BLACK_THRESH = 40         # 黑色像素阈值
    EDGE_CHECK_SIZE = 2       # 角点检查半径（减小以提高速度）
    MIN_BLACK_RATIO = 0.3     # 角点邻域黑像素占比阈值（降低以减少计算）
    DETECT_INTERVAL = 1       # 检测间隔（帧）- 改为每帧检测以提高响应
    MAX_MISSES = 2            # 最大连续丢失帧数（增加容错）
    MORPH_KERNEL_SIZE = 3     # 形态学操作内核大小

    # 新增性能优化参数
    SKIP_EDGE_CHECK_WHEN_STABLE = True  # 稳定状态时跳过边缘检查
    USE_SIMPLIFIED_KALMAN = True        # 使用简化卡尔曼滤波

    def __init__(self):
        self.kf = None
        self.last_valid_corners = None
        self.current_state = "INIT"
        self.consecutive_misses = 0
        self.stable_count = 0
        self.detect_count = 0

    def check_corner_has_black_edge(self, img, corner_x, corner_y):
        """验证角点附近是否存在连续黑边"""
        x_start = max(0, corner_x - self.EDGE_CHECK_SIZE)
        x_end = min(img.width()-1, corner_x + self.EDGE_CHECK_SIZE)
        y_start = max(0, corner_y - self.EDGE_CHECK_SIZE)
        y_end = min(img.height()-1, corner_y + self.EDGE_CHECK_SIZE)

        # 检查有效区域
        if x_end <= x_start or y_end <= y_start:
            return False

        black_count = 0
        total_pixels = (x_end - x_start + 1) * (y_end - y_start + 1)

        for y in range(y_start, y_end+1):
            for x in range(x_start, x_end+1):
                if img.get_pixel(x, y) <= self.BLACK_THRESH:
                    black_count += 1

        return (black_count / total_pixels) >= self.MIN_BLACK_RATIO

    def process_frame(self, img):
        """处理一帧图像，返回检测结果 - 优化版本"""
        rect_status = "Not Found"
        morph_status = "Normal"
        current_corners = None

        # ==== 优化的检测逻辑 ====
        if self.detect_count % self.DETECT_INTERVAL == 0:
            # 直接在原图上进行二值化，避免复制
            gray_img = img.to_grayscale(copy=False) if img.format() != image.GRAYSCALE else img
            bin_img = gray_img.binary([(self.BINARY_THRESH_LOW, self.BINARY_THRESH_HIGH)])

            # 矩形检测 - 降低阈值以提高检测速度
            raw_rects = bin_img.find_rects(threshold=6000)
            target_rect = None

            if raw_rects:
                # 快速面积筛选 - 只检查第一个符合条件的
                for rect in raw_rects:
                    area = rect.w() * rect.h()
                    if self.MIN_AREA <= area <= self.MAX_AREA:
                        target_rect = rect
                        break

            if target_rect:
                corners = target_rect.corners()

                # 首先验证和过滤角点坐标
                corners = self.validate_corner_coordinates(corners)

                if len(corners) == 0:
                    rect_status = "No Valid Corners"
                    target_rect = None
                else:
                    # 优化的边缘检查：稳定状态时跳过详细检查
                    if self.SKIP_EDGE_CHECK_WHEN_STABLE and self.current_state == "STABLE":
                        valid_corners = corners  # 直接使用所有角点
                    else:
                        # 简化的边缘检查
                        valid_corners = []
                        for (x, y) in corners:
                            if self.check_corner_has_black_edge_fast(gray_img, x, y):
                                valid_corners.append((x, y))

                    # 如果只有3个角点，尝试补全第4个角点
                    if len(valid_corners) == 3:
                        completed_corners = self.complete_rectangle_from_3_points(valid_corners)
                        if len(completed_corners) == 4:
                            valid_corners = completed_corners
                            rect_status = "3->4 Completed"
                        else:
                            rect_status = "3 Points Only"
                    elif len(valid_corners) == 4:
                        rect_status = "4 Points Found"
                    elif len(valid_corners) < 3:
                        rect_status = f"Insufficient Points ({len(valid_corners)})"

                    if len(valid_corners) >= 3:  # 接受3个或4个有效角点
                        self.consecutive_misses = 0

                        # 使用验证后的角点计算中心点
                        if len(valid_corners) >= 4:
                            # 使用4个角点计算更准确的中心
                            cx = sum(p[0] for p in valid_corners[:4]) // 4
                            cy = sum(p[1] for p in valid_corners[:4]) // 4
                        else:
                            # 使用3个角点计算中心
                            cx = sum(p[0] for p in valid_corners) // len(valid_corners)
                            cy = sum(p[1] for p in valid_corners) // len(valid_corners)

                        w, h = target_rect.w(), target_rect.h()

                        # 简化的卡尔曼滤波或直接使用检测结果
                        if self.USE_SIMPLIFIED_KALMAN:
                            if self.kf is None:
                                self.kf = KalmanFilter()
                                self.kf.init_with_rect(cx, cy, w, h)
                                self.stable_count = 1
                                if rect_status == "":
                                    rect_status = "New Track"
                            else:
                                # 简化的更新逻辑
                                if abs(w - self.kf.x[2]) < w * 0.3:  # 30%变化容忍度
                                    self.kf.update([cx, cy, w, h])
                                    self.stable_count += 1
                                    if rect_status == "":
                                        rect_status = "Filtered"
                                else:
                                    rect_status = "Size Jump"
                        else:
                            # 直接使用检测结果，不进行卡尔曼滤波
                            if rect_status == "":
                                rect_status = "Direct"

                        # 使用验证后的有效角点
                        current_corners = valid_corners
                        self.last_valid_corners = current_corners

                    # 快速状态切换
                    if self.current_state == "INIT" and self.stable_count >= 2:  # 减少稳定帧数要求
                        self.current_state = "STABLE"
                    elif self.current_state == "LOST":
                        self.current_state = "STABLE"
                    else:
                        rect_status = f"Insufficient Valid Points ({len(valid_corners)})"
            else:
                self.consecutive_misses += 1
                if self.consecutive_misses > self.MAX_MISSES:
                    self.current_state = "LOST"
                    self.kf = None
                elif self.current_state == "STABLE":
                    self.current_state = "LOST"

        self.detect_count += 1

        # 返回处理结果
        return {
            "corners": current_corners or self.last_valid_corners,
            "state": self.current_state,
            "rect_status": rect_status,
            "morph_status": morph_status
        }

    def check_corner_has_black_edge_fast(self, img, corner_x, corner_y):
        """快速边缘检查版本"""
        # 减少检查区域
        check_size = max(1, self.EDGE_CHECK_SIZE - 1)
        x_start = max(0, corner_x - check_size)
        x_end = min(img.width()-1, corner_x + check_size)
        y_start = max(0, corner_y - check_size)
        y_end = min(img.height()-1, corner_y + check_size)

        if x_end <= x_start or y_end <= y_start:
            return True  # 边界情况直接通过

        # 采样检查而非全部像素
        black_count = 0
        total_count = 0

        for y in range(y_start, y_end+1, 2):  # 每隔一个像素检查
            for x in range(x_start, x_end+1, 2):
                total_count += 1
                if img.get_pixel(x, y) <= self.BLACK_THRESH:
                    black_count += 1

        return (black_count / max(total_count, 1)) >= (self.MIN_BLACK_RATIO - 0.1)

    def validate_corner_coordinates(self, corners):
        """验证角点坐标的有效性，过滤无效坐标"""
        if not corners:
            return []

        valid_corners = []
        for corner in corners:
            x, y = corner[0], corner[1]

            # 检查坐标是否为有效数值
            if (isinstance(x, (int, float)) and isinstance(y, (int, float)) and
                not math.isnan(x) and not math.isnan(y) and
                not math.isinf(x) and not math.isinf(y)):

                # 检查坐标是否在合理范围内
                if (0 <= x < self.DETECT_WIDTH and 0 <= y < self.DETECT_HEIGHT):
                    valid_corners.append((int(x), int(y)))
                else:
                    print(f"Warning: Corner ({x}, {y}) out of bounds, skipping")
            else:
                print(f"Warning: Invalid corner coordinates ({x}, {y}), skipping")

        return valid_corners

    def complete_rectangle_from_3_points(self, corners):
        """从3个有效角点计算第4个角点"""
        if len(corners) != 3:
            return corners

        try:
            p1, p2, p3 = corners[0], corners[1], corners[2]

            # 尝试三种可能的平行四边形配置
            # 配置1: p1->p2 平行于 p3->p4
            p4_option1 = (p3[0] + p2[0] - p1[0], p3[1] + p2[1] - p1[1])

            # 配置2: p1->p3 平行于 p2->p4
            p4_option2 = (p2[0] + p3[0] - p1[0], p2[1] + p3[1] - p1[1])

            # 配置3: p2->p1 平行于 p3->p4
            p4_option3 = (p3[0] + p1[0] - p2[0], p3[1] + p1[1] - p2[1])

            # 检查每个选项的合理性
            options = [p4_option1, p4_option2, p4_option3]

            for p4 in options:
                # 边界检查
                if (0 <= p4[0] < self.DETECT_WIDTH and 0 <= p4[1] < self.DETECT_HEIGHT):
                    # 距离合理性检查
                    distances = [math.sqrt((p4[0] - p[0])**2 + (p4[1] - p[1])**2) for p in corners]
                    max_distance = max(self.DETECT_WIDTH, self.DETECT_HEIGHT) / 2

                    if all(d < max_distance for d in distances):
                        # 检查是否形成合理的矩形
                        if self.is_reasonable_rectangle(corners + [p4]):
                            return corners + [p4]

            return corners

        except Exception:
            return corners

    def is_reasonable_rectangle(self, four_corners):
        """检查4个角点是否形成合理的矩形"""
        if len(four_corners) != 4:
            return False

        try:
            # 计算四条边长
            sides = []
            for i in range(4):
                p1 = four_corners[i]
                p2 = four_corners[(i+1) % 4]
                side_length = math.sqrt((p2[0] - p1[0])**2 + (p2[1] - p1[1])**2)
                sides.append(side_length)

            # 检查对边是否大致相等（允许30%误差）
            if abs(sides[0] - sides[2]) > max(sides[0], sides[2]) * 0.3:
                return False
            if abs(sides[1] - sides[3]) > max(sides[1], sides[3]) * 0.3:
                return False

            # 检查长宽比是否合理（不超过5:1）
            max_side = max(sides)
            min_side = min(sides)
            if min_side > 0 and max_side / min_side > 5:
                return False

            return True

        except Exception:
            return False
def calculate_error(center_x, center_y, screen_center_x, screen_center_y):
    """计算并返回中心点与屏幕中心的误差"""
    if center_x is None or center_y is None:
        return None
    dx = center_x - screen_center_x
    dy = center_y - screen_center_y
    return (dx, dy)

def draw_error_info(img, error, screen_center_x, screen_center_y, center_x, center_y):
    """在图像上绘制误差相关信息"""
    if error is None:
        return

    # 1. 显示误差值文本
    dx, dy = error
#    img.draw_string(5, 5, f"Error: ({dx}, {dy})", color=(255, 255, 255), scale=1.5)

    # 2. 绘制屏幕中心点（绿色十字）
    img.draw_cross(screen_center_x, screen_center_y, color=(0,255,0), size=10)

    # 3. 绘制中心点连线（黄色线）
    if center_x is not None and center_y is not None:
        img.draw_line(center_x, center_y, screen_center_x, screen_center_y, color=(255,255,0), thickness=1)

def draw_detection_results(img, corners, state, trajectory, max_points,
                           trajectory_color, trajectory_thickness):
    """在图像上绘制检测结果和轨迹，返回中心点坐标"""

    # 验证角点坐标的有效性
    def is_valid_corner(corner):
        """验证单个角点是否有效"""
        if not corner or len(corner) != 2:
            return False
        x, y = corner[0], corner[1]
        return (isinstance(x, (int, float)) and isinstance(y, (int, float)) and
                not math.isnan(x) and not math.isnan(y) and
                not math.isinf(x) and not math.isinf(y) and
                x >= 0 and y >= 0 and x < 320 and y < 240)

    if corners and len(corners) >= 3:
        # 过滤有效角点
        valid_corners = [corner for corner in corners if is_valid_corner(corner)]

        if len(valid_corners) < 3:
            print(f"Warning: Only {len(valid_corners)} valid corners for drawing")
            return None, None

        # 状态颜色映射
        if state == "STABLE":
            color = (0, 255, 0)  # 绿色
        elif len(valid_corners) == 3:
            color = (255, 255, 0)  # 黄色 - 3个角点
        else:
            color = (255, 0, 0)  # 红色 - 不稳定

        # 1. 绘制轮廓线
        if len(valid_corners) == 4:
            # 绘制完整矩形
            for i in range(4):
                start_pt = valid_corners[i]
                end_pt = valid_corners[(i+1) % 4]
                img.draw_line(start_pt[0], start_pt[1], end_pt[0], end_pt[1],
                             color=color, thickness=2)
        elif len(valid_corners) == 3:
            # 绘制三角形
            for i in range(3):
                start_pt = valid_corners[i]
                end_pt = valid_corners[(i+1) % 3]
                img.draw_line(start_pt[0], start_pt[1], end_pt[0], end_pt[1],
                             color=color, thickness=2)

        # 2. 标记角点
        for i, (x, y) in enumerate(valid_corners):
            img.draw_circle(x, y, 5, color=(255,0,0), thickness=2)
            # 如果只有3个角点，显示编号
            if len(valid_corners) == 3:
                img.draw_string(x+8, y-8, str(i+1), color=(255, 255, 255), scale=1)

        # 3. 标记中心点
        center_x = sum(p[0] for p in valid_corners) // len(valid_corners)
        center_y = sum(p[1] for p in valid_corners) // len(valid_corners)

        # 验证中心点坐标
        if is_valid_corner((center_x, center_y)):
            img.draw_cross(center_x, center_y, color=(0,0,255), size=10)
            return center_x, center_y
        else:
            print(f"Warning: Invalid center point ({center_x}, {center_y})")
            return None, None

    return None, None

def record_data(trajectory, max_trajectory, error, max_errors):
    """记录轨迹和误差数据，保持列表长度不超过最大值"""
    if center_x is not None and center_y is not None:
        # 记录轨迹点
        trajectory.append((center_x, center_y))
        if len(trajectory) > max_trajectory:
            trajectory.pop(0)

    if error is not None:
        # 记录误差值
        errors.append(error)
        if len(errors) > max_errors:
            errors.pop(0)

def display_debug_info(img, result, trajectory_length, error):
    """显示调试信息"""
    fps_value = clock.fps()

    # 在图像上显示状态信息
#    img.draw_string(5, 25, f"State: {result['state']}", color=(255, 255, 255), scale=1.5)
#    img.draw_string(5, 45, f"Status: {result['rect_status']}", color=(255, 255, 255), scale=1.5)
#    img.draw_string(5, 65, f"Morph: {result['morph_status']}", color=(255, 255, 255), scale=1.5)

    # 控制台打印信息
    error_display = error if error else (0, 0)
#    print("FPS:%.1f | State:%s | Status:%s | Morph:%s | Traj:%d | Err:(%d,%d)" % (
#        fps_value, result['state'], result['rect_status'],
#        result['morph_status'], trajectory_length, error_display[0], error_display[1]))

# ==================== 性能监控函数 ====================
def monitor_performance():
    """监控系统性能"""
    import gc
    free_mem = gc.mem_free()
    alloc_mem = gc.mem_alloc()
    total_mem = free_mem + alloc_mem
    mem_usage = (alloc_mem / total_mem) * 100

    print(f"Memory: {mem_usage:.1f}% used ({alloc_mem}/{total_mem} bytes)")
    return mem_usage

def optimize_memory():
    """内存优化"""
    gc.collect()
    gc.threshold(gc.mem_free() // 4 + gc.mem_alloc())


# ==================== 硬件初始化 - 优化版本 ====================
def setup_hardware():
    sensor = Sensor()
    sensor.reset()

    # 设置帧大小
    sensor.set_framesize(width=WhiteRectangleDetector.DETECT_WIDTH,
                         height=WhiteRectangleDetector.DETECT_HEIGHT)

    # 使用RGB565格式以获得更好的性能
    sensor.set_pixformat(Sensor.RGB565)

    # 优化摄像头参数以提高稳定性和帧率
    try:
        # 设置自动增益控制 - 关闭以获得稳定图像
        sensor.set_auto_gain(False, gain_db=10)  # 固定增益

        # 设置自动白平衡 - 关闭以减少处理时间
        sensor.set_auto_whitebal(False)

        # 设置自动曝光 - 使用固定曝光时间
        sensor.set_auto_exposure(False, exposure_us=8000)  # 8ms曝光

        # 设置对比度和亮度
        sensor.set_contrast(1)   # 提高对比度有助于白色检测
        sensor.set_brightness(0) # 标准亮度
        sensor.set_saturation(0) # 标准饱和度

        # 关闭镜像和翻转以减少处理
        sensor.set_hmirror(False)
        sensor.set_vflip(False)

    except Exception as e:
        print("Warning: Some sensor optimizations failed:", e)

    # 初始化显示
    Display.init(Display.VIRT,
                 WhiteRectangleDetector.DETECT_WIDTH,
                 WhiteRectangleDetector.DETECT_HEIGHT)
    MediaManager.init()

    # 启动传感器
    sensor.run()

    # 预热摄像头 - 拍摄几帧以稳定图像
    print("Camera warming up...")
    for i in range(10):
        sensor.snapshot()
        time.sleep(0.1)
    print("Camera ready!")

    return sensor


#引脚gpio初始化pwm初始化
def fpioa_init():
    global fpioa
    # 创建FPIOA对象，用于初始化引脚功能配置
    fpioa = FPIOA()

    # 设置引脚功能，将指定的引脚配置为普通GPIO功能,
    fpioa.set_function(62,FPIOA.GPIO62)
    fpioa.set_function(20,FPIOA.GPIO20)
    fpioa.set_function(63,FPIOA.GPIO63)

    # 设置二维云台引脚控制
    fpioa.set_function(36, FPIOA.GPIO36)# GPIO36
    fpioa.set_function(37, FPIOA.GPIO37)# GPIO37

    fpioa.set_function(52, FPIOA.PWM4)  # PWM4
    fpioa.set_function(42, FPIOA.PWM0)  # PWM0


    fpioa.set_function(34, FPIOA.GPIO34)# GPIO34
    fpioa.set_function(35, FPIOA.GPIO35)# GPIO35
    # 激光笔设置
    fpioa.set_function(47, FPIOA.GPIO47)  # GPIO47
#----------------------LED相关-START----------------------

# 实例化LED引脚
def init_led():
    global LED
    # 实例化Pin62, Pin20, Pin63为输出，分别用于控制红、绿、蓝三个LED灯
    LED_R = Pin(62, Pin.OUT, pull=Pin.PULL_NONE, drive=7)  # 红灯
    LED_G = Pin(20, Pin.OUT, pull=Pin.PULL_NONE, drive=7)  # 绿灯
    LED_B = Pin(63, Pin.OUT, pull=Pin.PULL_NONE, drive=7)  # 蓝灯
    # 板载RGB灯是共阳结构，设置引脚为高电平时关闭灯，低电平时点亮灯
    # 初始化时先关闭所有LED灯
    LED_R.high()  # 关闭红灯
    LED_G.high()  # 关闭绿灯
    LED_B.high()  # 关闭蓝灯
    # 基础点灯试验：选择一个LED灯并让其闪烁
    # 默认选择红色LED灯，后续可以通过变量改变需要控制的灯
    LED = LED_G  # 当前控制的LED为红色LED

# LED闪烁测试函数
def led_test(LED):
    LED.low()   # 点亮当前选择的LED
    time.sleep(0.5)  # 等待0.5秒
    LED.high()  # 熄灭当前选择的LED
    time.sleep(0.5)  # 等待0.5秒from machine import Pin


#----------------------LED相关-END-------------------------




#----------------------增强PID控制器-START----------------------
class EnhancedPIDController:
    def __init__(self, kp, ki, kd, max_output=150, min_output=-150,
                 alpha=0.2, beta=0.7, deadzone=3):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_output = max_output
        self.min_output = min_output
        self.alpha = alpha  # 低通滤波器系数
        self.beta = beta    # 积分分离阈值
        self.deadzone = deadzone  # 死区范围

        # 重置内部状态
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.last_error = 0.0
        self.last_deriv = 0.0

    def update(self, error):
        # 死区处理
        if abs(error) < self.deadzone:
            return 0

        # 积分分离：当误差较大时减小积分影响
        integral_weight = 1.0 if abs(error) < self.beta * self.max_output else 0.3

        # 积分项（带抗饱和）
        self.integral += error
        integral = self.ki * self.integral * integral_weight

        # 微分项（带一阶低通滤波）
        deriv = error - self.last_error
        filtered_deriv = self.alpha * deriv + (1 - self.alpha) * self.last_deriv
        derivative = self.kd * filtered_deriv

        # 更新状态
        self.last_error = error
        self.last_deriv = deriv

        # 比例项
        proportional = self.kp * error

        # 输出合成
        output = proportional + integral + derivative

        # 输出限幅
        output = max(min(output, self.max_output), self.min_output)

        return output



##-----------------------增强PID控制器-END----------------------

##-----------------------串口通信管理器-START----------------------
class SimpleUART:
    def __init__(self):
        self.fpioa = FPIOA()
        self.uart_instances = {}

    def init_uart(self, uart_num, tx_pin, rx_pin, baud=115200):
        """初始化指定UART端口"""
        if uart_num == UART.UART1:
            self.fpioa.set_function(tx_pin, self.fpioa.UART1_TXD)
            self.fpioa.set_function(rx_pin, self.fpioa.UART1_RXD)
        elif uart_num == UART.UART2:
            self.fpioa.set_function(tx_pin, self.fpioa.UART2_TXD)
            self.fpioa.set_function(rx_pin, self.fpioa.UART2_RXD)
        elif uart_num == UART.UART3:
            self.fpioa.set_function(tx_pin, self.fpioa.UART3_TXD)
            self.fpioa.set_function(rx_pin, self.fpioa.UART3_RXD)
        elif uart_num == UART.UART4:
            self.fpioa.set_function(tx_pin, self.fpioa.UART4_TXD)
            self.fpioa.set_function(rx_pin, self.fpioa.UART4_RXD)

        self.uart_instances[uart_num] = UART(uart_num, baudrate=baud)
        return self.uart_instances[uart_num]

    def send(self, uart_num, message):
        """通过指定UART发送数据"""
        if uart_num not in self.uart_instances:
            raise ValueError(f"UART{uart_num}未初始化")
        if not message.endswith('\n'):
            message += '\n'
        return self.uart_instances[uart_num].write(message)

    def receive(self, uart_num, timeout=1):
        """从指定UART接收数据"""
        if uart_num not in self.uart_instances:
            raise ValueError(f"UART{uart_num}未初始化")

        start_time = time.time()
        while time.time() - start_time < timeout:
            data = self.uart_instances[uart_num].read()
            if data:
                try:
                    return data.decode('utf-8', 'ignore').strip()
                except Exception:
                    return str(data)
            time.sleep(0.05)
        return 1

    def close(self, uart_num=None):
        """关闭指定或全部UART"""
        if uart_num:
            if uart_num in self.uart_instances:
                self.uart_instances[uart_num].deinit()
                del self.uart_instances[uart_num]
        else:
            for uart in self.uart_instances.values():
                uart.deinit()
            self.uart_instances.clear()

class GimbalController:
    def __init__(self, uart_manager):
        self.uart_mgr = uart_manager

    def enable_motor(self, value):
        """使能电机"""
        self.uart_mgr.send(UART.UART2, f"ENABLE:{value}")
#        response = self.uart_mgr.receive(UART.UART2)
#        return response

    def set_speed(self, value):
        """设置电机速度"""
        self.uart_mgr.send(UART.UART2, f"SPEED:{value}")
#        response = self.uart_mgr.receive(UART.UART2)
#        return response

    def set_move_step(self, step):
        """设置移动步数"""
        self.uart_mgr.send(UART.UART2, f"MOVE:{step}")
#        response = self.uart_mgr.receive(UART.UART2)
#        return response
    def set_angle(self, angle):
        """设置舵机角度"""
        # 确保角度在限制范围内
        angle = max(Servo_dowm_limit, min(Servo_up_limit, angle))
        # 可以在这里添加其他舵机的限制检查
        self.uart_mgr.send(UART.UART2, f"ANGLE:{angle}")
#        response = self.uart_mgr.receive(UART.UART2)
#        return response
#-----------------------串口通信管理器-END----------------------

# ==================== 主程序 ====================
print("Initializing hardware...")
sensor = setup_hardware()
clock = time.clock()
detector = WhiteRectangleDetector()

# 性能优化设置
optimize_memory()
print("Initial memory usage:")
monitor_performance()

fpioa = None
fpioa_init()
init_led()

print("Hardware initialization complete!")

Laser = Pin(47, Pin.OUT, pull=Pin.PULL_NONE, drive=7)  # 激光笔引脚
Laser.high()  # 默认关闭激光笔
# 中心点轨迹记录
trajectory = []  # 存储中心点坐标
MAX_TRAJECTORY_POINTS = 50  # 最大存储点数量
TRAJECTORY_COLOR = (0, 255, 255)  # 轨迹颜色（青色）
TRAJECTORY_THICKNESS = 2  # 轨迹线粗细

# 误差值存储
errors = []  # 存储误差值，格式为(dx, dy)
MAX_ERRORS = 50  # 最大存储的误差值数量

# 屏幕中心点（计算一次即可）
SCREEN_CENTER_X = WhiteRectangleDetector.DETECT_WIDTH // 2
SCREEN_CENTER_Y = WhiteRectangleDetector.DETECT_HEIGHT // 2


#舵机1
Servo_dowm_limit = 600 # 舵机下限角度
Servo_up_limit = 1000  # 舵机上限角度
Servo_mid = 800  # 舵机中间角度
#Servo_dowm_limit = 650 # 舵机下限角度
#Servo_up_limit = 950  # 舵机上限角度
#Servo_mid = 750  # 舵机中间角度
Servo_current = Servo_mid  # 当前舵机角度
# #舵机2
# Servo_dowm_limit = 600 # 舵机下限角度
# Servo_up_limit = 700  # 舵机上限角度
# Servo_mid = 650  # 舵机中间角度
# #舵机3
# Servo_dowm_limit = 600 # 舵机下限角度
# Servo_up_limit = 700  # 舵机上限角度
# Servo_mid = 650  # 舵机中间角度


# 创建UART管理器
uart_mgr = SimpleUART()

# 初始化UART2（GPIO5-TX, GPIO6-RX）
uart_mgr.init_uart(UART.UART2, 5, 6)
gimbal_ctrl = GimbalController(uart_mgr)




# 任务一不需要

#任务二

# receive()
task = 2
try:
    if task == 1:
        # 任务一：不需要
        #胡鑫700
        gimbal_ctrl.set_angle(800)

        Laser.high()
    elif task == 2:
        # 任务二：定点跟踪
        Laser.high()
        gimbal_ctrl.set_speed(200)  # 设置速度为500
        gimbal_ctrl.set_angle(Servo_mid)  # 设置舵机1到中间位置
        #拓展PID控制器初始化（用于增强响应）
        e_pid_x = EnhancedPIDController(kp=0.4, ki=0., kd=0, max_output=1000, min_output=-200, alpha=1, beta=9999, deadzone=3)
        e_pid_y = EnhancedPIDController(kp=0.05, ki=0, kd=0.1, max_output=20, min_output=-20, alpha=1, beta=0.7, deadzone=3)
#        e_pid_x = EnhancedPIDController(kp=0.1, ki=0, kd=0, max_output=1000, min_output=-1000, alpha=1, beta=9999, deadzone=3)
#        e_pid_y = EnhancedPIDController(kp=0.05, ki=0, kd=0, max_output=20, min_output=-20, alpha=1, beta=0.7, deadzone=3)

        # 性能优化变量
        frame_count = 0
        display_interval = 1  # 每帧都显示
        control_interval = 1  # 每帧都控制

        while True:
                clock.tick()
                img = sensor.snapshot()
                frame_count += 1

                # 处理当前帧
                result = detector.process_frame(img)
                corners = result["corners"]

                # 快速计算中心点（避免复杂绘制）
                center_x, center_y = None, None
                if corners and len(corners) >= 3:
                    center_x = sum(p[0] for p in corners) // len(corners)
                    center_y = sum(p[1] for p in corners) // len(corners)

                # 计算误差
                error = calculate_error(center_x, center_y, SCREEN_CENTER_X , SCREEN_CENTER_Y )

                # 控制逻辑 - 每帧执行
                if frame_count % control_interval == 0:
#                    if error is not None:
                    e_step_x = e_pid_x.update(error[0])
                    e_step_y = e_pid_y.update(-error[1])

                    # 减少打印频率以提高性能
                    if frame_count % 10 == 0:  # 每10帧打印一次
                        print(f"Err:({error[0]},{error[1]}) Step:({e_step_x},{e_step_y})")

                    # x轴为步进电机
                    if abs(e_step_x) > 1:  # 只有显著移动才发送命令
                        gimbal_ctrl.set_move_step(e_step_x)

                    # y轴为舵机
                    if abs(e_step_y) > 1:  # 只有显著移动才发送命令
                        Servo_current = Servo_current + e_step_y
                        Servo_current = max(Servo_dowm_limit, min(Servo_up_limit, Servo_current))
                        gimbal_ctrl.set_angle(Servo_current)
#                    else:
#                        # 只在状态改变时重置PID
##                        if frame_count % 5 == 0:
##                            e_pid_x.reset()
##                            e_pid_y.reset()
#                            gimbal_ctrl.set_move_step(-300)

                    # 激光控制
                    if error is not None and math.sqrt(error[0]**2 + error[1]**2) < 20:
                        Laser.low()

                # 显示逻辑 - 减少绘制以提高帧率
                if frame_count % display_interval == 0:
                    # 简化绘制
                    print(corners)
                    if corners and len(corners) >= 3:
                        color = (0, 255, 0) if result["state"] == "STABLE" else (255, 0, 0)
                        # 只绘制中心点和简单框架
                        img.draw_cross(center_x, center_y, color=(0,0,255), size=8)
                        # 绘制简化的矩形
                        if len(corners) == 4:
                            for i in range(4):
                                start_pt = corners[i]
                                end_pt = corners[(i+1) % 4]
                                img.draw_line(start_pt[0], start_pt[1], end_pt[0], end_pt[1], color=color, thickness=1)

                    # 绘制屏幕中心
                    img.draw_cross(SCREEN_CENTER_X, SCREEN_CENTER_Y, color=(0,255,0), size=6)

                    # 显示FPS
                    fps = clock.fps()
                    img.draw_string(5, 5, f"FPS:{fps:.1f}", color=(255, 255, 255), scale=1)

                    Display.show_image(img)

                # 内存管理 - 减少频率
                if frame_count % 20 == 0:
                    gc.collect()
    elif task == 3:
        # 任务三：旋转跟踪
        Laser.high()
        #拓展PID控制器初始化（用于增强响应）
        e_pid_x = EnhancedPIDController(kp=0.8, ki=0.008, kd=0, max_output=300, min_output=-300, alpha=1, beta=0.7, deadzone=1)
        e_pid_y = EnhancedPIDController(kp=0.05, ki=0, kd=0, max_output=20, min_output=-20, alpha=1, beta=0.7, deadzone=1)
        gimbal_ctrl.set_angle(Servo_mid)  # 设置舵机1到中间位置
        # 初始状态
        detected = False
        search_speed = 200  # 初始搜索速度
        verify_speed = 1000   # 验证阶段的低速
        #旋转找矩形
        while not detected:
            # 以搜索速度旋转
            gimbal_ctrl.set_speed(search_speed)
            img = sensor.snapshot()
            # 处理当前帧
            result = detector.process_frame(img)
            corners = result["corners"]

            # 绘制检测结果和轨迹（如果有的话）

            # 初步筛选：角点数量检查
            if len(corners) >= 2:

                #固定向右旋转
                while True:
                    # 减速进入验证阶段
                    gimbal_ctrl.set_speed(verify_speed)

                    # 正式矩形检测
                    result = detector.process_frame(img)  # 可能需要使用不同的检测方法
                    corners = result["corners"]
                    if len(corners) == 4:
                        detected = True
                        break
                    else:
                        # 不是有效矩形，恢复搜索速度
                        gimbal_ctrl.set_speed(search_speed)
                        break
                    #可添加命令快速旋转
                    # if ( ){
                    #     gimbal_ctrl.set_move_step(1000)  # 快速旋转
                    # }
                    # if
            #确认矩形慢慢识别
            while True:
                            # 绘制检测结果和轨迹
                corners = result["corners"]
                center_x, center_y = draw_detection_results(
                    img, corners, result["state"],
                    trajectory, MAX_TRAJECTORY_POINTS,
                    TRAJECTORY_COLOR, TRAJECTORY_THICKNESS
                )
    #            uart_mgr.send(UART.UART2, "MOVE:1000")
                # 计算误差
                error = calculate_error(center_x, center_y, SCREEN_CENTER_X + 5, SCREEN_CENTER_Y - 15)


    #            print(error)
    #            gimbal_ctrl.set_move_step(1000)
                if error is not None:
        #            step_x = pid_x.update(error_x)
        #            step_y = pid_y.update(-error_y)

                    e_step_x = e_pid_x.update(error[0])
                    e_step_y = e_pid_y.update(-error[1])
                    print(f"X轴误差: {error[0]}, Y轴误差: {error[1]}")
                    print(f"X轴步数: {e_step_x}, Y轴步数: {e_step_y}")

                    # x轴为步进电机
                    gimbal_ctrl.set_move_step(e_step_x)
                    # y轴为舵机
                    Servo_current = Servo_current + e_step_y
                    if Servo_current < Servo_dowm_limit:
                        Servo_current = Servo_dowm_limit
                    elif Servo_current > Servo_up_limit:
                        Servo_current = Servo_up_limit
                    gimbal_ctrl.set_angle(Servo_current)
                else:
    #                print("未检测到误差，停止移动")
                    e_pid_x.reset()
                    e_pid_y.reset()

                if error is not None and math.sqrt(error[0]**2 + error[1]**2) < 20:
                    Laser.low()
    #            # 绘制误差相关信息
#                draw_error_info(img, error, SCREEN_CENTER_X, SCREEN_CENTER_Y, center_x, center_y)

                # 记录数据
                record_data(trajectory, MAX_TRAJECTORY_POINTS, error, MAX_ERRORS)

        #        # 显示调试信息
    #          display_debug_info(img, result, len(trajectory), error)

                # 显示处理后的图像
                Display.show_image(img)

                gc.collect()

    elif task == 4:
        # 任务4：定点跟踪
        Laser.high()
        gimbal_ctrl.set_speed(200)  # 设置速度为500
        gimbal_ctrl.set_angle(Servo_mid)  # 设置舵机1到中间位置
        #拓展PID控制器初始化（用于增强响应）
        e_pid_x = EnhancedPIDController(kp=0.6, ki=0, kd=0, max_output=150, min_output=-150, alpha=1, beta=999, deadzone=3)
        e_pid_y = EnhancedPIDController(kp=0.05, ki=0, kd=0, max_output=20, min_output=-20, alpha=1, beta=0.7, deadzone=3)

        while True:
                clock.tick()
                img = sensor.snapshot()

                # 处理当前帧
                result = detector.process_frame(img)

                # 绘制检测结果和轨迹
                corners = result["corners"]
                center_x, center_y = draw_detection_results(
                    img, corners, result["state"],
                    trajectory, MAX_TRAJECTORY_POINTS,
                    TRAJECTORY_COLOR, TRAJECTORY_THICKNESS
                )
    #            uart_mgr.send(UART.UART2, "MOVE:1000")
                # 计算误差
                error = calculate_error(center_x, center_y, SCREEN_CENTER_X + 5, SCREEN_CENTER_Y - 15)


    #            print(error)
    #            gimbal_ctrl.set_move_step(1000)
                if error is not None:
        #            step_x = pid_x.update(error_x)
        #            step_y = pid_y.update(-error_y)

                    e_step_x = e_pid_x.update(error[0])
                    e_step_y = e_pid_y.update(-error[1])
                    print(f"X轴误差: {error[0]}, Y轴误差: {error[1]}")
                    print(f"X轴步数: {e_step_x}, Y轴步数: {e_step_y}")

                    # x轴为步进电机
                    gimbal_ctrl.set_move_step(e_step_x)
                    # y轴为舵机
                    Servo_current = Servo_current + e_step_y
                    if Servo_current < Servo_dowm_limit:
                        Servo_current = Servo_dowm_limit
                    elif Servo_current > Servo_up_limit:
                        Servo_current = Servo_up_limit
                    gimbal_ctrl.set_angle(Servo_current)
                else:
    #                print("未检测到误差，停止移动")
                    e_pid_x.reset()
                    e_pid_y.reset()

                if error is not None and math.sqrt(error[0]**2 + error[1]**2) < 20:
                    Laser.low()
    #            # 绘制误差相关信息
                draw_error_info(img, error, SCREEN_CENTER_X, SCREEN_CENTER_Y, center_x, center_y)

                # 记录数据
                record_data(trajectory, MAX_TRAJECTORY_POINTS, error, MAX_ERRORS)

        #        # 显示调试信息
    #          display_debug_info(img, result, len(trajectory), error)

                # 显示处理后的图像
                Display.show_image(img)

                gc.collect()


except KeyboardInterrupt:
    print("User stopped")
except Exception as e:
    print("Critical error: %s" % str(e))
finally:
    sensor.stop()
    Display.deinit()
    MediaManager.deinit()

