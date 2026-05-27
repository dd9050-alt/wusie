# ====================================================================================
# 任务框架基础模块（Setup Module）
# ====================================================================================
# 功能：定义物流搬运机器人核心任务管理框架，包含以下组件：
#   1. Logger_Setup()         — 日志系统初始化工具函数
#   2. myObject               — 视觉目标物类（物块/线条/原料盘），封装颜色检测、位置追踪
#   3. Correction_PosDef      — 位置纠正区域枚举（原料区/加工区/暂存区）
#   4. MissionDef             — 普通任务定义类（非时变任务，如机械臂操作、视觉纠正）
#   5. MissionDef_t           — 时变任务定义类（继承 MissionDef，增加时间列表，用于 AGV 行走）
#   6. MissionManager         — 任务管理器（两级分层状态机，调度 22 个子任务按序执行）
#
# 设计模式：分层状态机（Hierarchical State Machine）
#   - 第一级：MissionManager 控制 22 个顶层子任务的切换顺序
#   - 第二级：每个 MissionDef 内部控制自身多阶段（Stage）的状态转移
#   - 并行：MissionManager 中还运行 3 个常驻子任务（视频帧捕获/标记显示/保存）
# ====================================================================================

# ------------------------------------------------------------------------------------
# 1. 标准库导入
# ------------------------------------------------------------------------------------
import os                                 # 操作系统接口，用于文件路径操作（chmod 等已注释）
from typing import List, Callable, Any, Union, Tuple, Optional  # 类型提示，提高代码可读性和 IDE 支持
import time                               # 时间模块，用于延时、计时、速度采样时间戳
import math                               # 数学模块，用于角度弧度转换（math.radians）
import numpy as np                        # NumPy 数值计算库，用于矩阵运算和坐标变换
from enum import Enum                     # 枚举类型，定义位置纠正区域等常量
import logging                            # Python 标准日志库，提供分级日志记录
import traceback                          # 异常追踪模块，用于打印完整的错误调用栈
from logging import Logger, DEBUG, INFO, WARNING, ERROR, CRITICAL  # 日志级别常量

# ------------------------------------------------------------------------------------
# 2. OpenCV 视频处理相关导入
# ------------------------------------------------------------------------------------
from cv2 import VideoCapture, VideoWriter # OpenCV 视频捕获和写入类（部分未直接使用，保留）
import cv2 as cv                          # OpenCV 计算机视觉库，用于图像处理和显示

# ------------------------------------------------------------------------------------
# 3. 项目内部模块导入
# ------------------------------------------------------------------------------------
from subsystems.Computer_Vision import Video_Stream  # 自定义视频流封装类，含帧缓冲区、形状信息
import mission.Math_Tools as MT          # 数学工具模块，提供均值滤波器 Average_Filter 等

# 以下为已注释的旧代码（权限/脚本调用相关，保留以备查）
# import sys
# import subprocess
# subprocess.call(['chmod', '+x', '/home/zhang/Logistic_Robot2025/proj/mission/run.sh'])
# os.system('chmod +x /home/zhang/Logistic_Robot2025/proj/mission/run.sh')


# ====================================================================================
# 函数：Logger_Setup — 初始化日志记录器
# ====================================================================================
def Logger_Setup(mission_code: str = "Logistic_Handling",
                 level_list: List[int] = [DEBUG, INFO, DEBUG]) -> Logger:
    """
    初始化公用日志记录器（同时输出到文件和控制台）

    工作流程：
      1. 创建名为 'public_logger' 的 Logger 对象
      2. 创建 FileHandler：将日志写入 proj/assets/logs/{mission_code}.log 文件
      3. 创建 StreamHandler：将日志输出到终端（控制台）
      4. 设置统一的日志格式：时:分:秒.毫秒 - 级别 - 消息内容
      5. 将两个 Handler 绑定到 Logger 并返回

    @param mission_code: 任务代码，决定日志文件名
                         例如 "debug_0716_1611" → 日志文件为 proj/assets/logs/debug_0716_1611.log
    @param level_list: 日志级别列表，包含 3 个元素：
            [0] level_logger          — Logger 自身的全局级别（低于此级别的直接丢弃）
            [1] level_file_handler    — 文件输出的最低级别
            [2] level_console_handler — 控制台输出的最低级别
          可选值：[DEBUG, INFO, WARNING, ERROR, CRITICAL]
          默认值：[DEBUG, INFO, DEBUG]
          说明：Logger 级别 ≤ Handler 级别才能输出，否则消息被 Logger 直接过滤
    @returns: 配置好的 Logger 对象，供后续任务使用
    """
    # 解包三个日志级别
    level_logger, level_file_handler, level_console_handler = level_list

    # 创建一个日志记录器，名称固定为 'public_logger'（全局唯一）
    logger = logging.getLogger('public_logger')
    logger.setLevel(level_logger)  # 设置 Logger 自身的过滤级别

    # 创建文件处理器 — 将日志持久化到磁盘文件
    file_handler = logging.FileHandler("proj/assets/logs/{}.log".format(mission_code))
    file_handler.setLevel(level_file_handler)  # 设置文件输出的最低级别

    # 创建终端处理器 — 将日志实时打印到控制台
    console_handler = logging.StreamHandler()
    console_handler.setLevel(level_console_handler)  # 设置控制台输出的最低级别（默认 DEBUG 最详细）

    # 创建格式化器 — 定义每条日志的输出格式
    # %(asctime)s.%(msecs)03d  → 时:分:秒.毫秒（如 07:16:16.123）
    # %(levelname)s            → 日志级别（DEBUG/INFO/WARNING/ERROR/CRITICAL）
    # %(message)s              → 用户自定义的日志消息
    # 如需显示完整日期，可将 datefmt 改为 '%Y-%m-%d %H:%M:%S'
    formatter = logging.Formatter('%(asctime)s.%(msecs)03d - %(levelname)s - %(message)s',
                                  datefmt='%H:%M:%S')

    # 将格式化器绑定到两个 Handler
    file_handler.setFormatter(formatter)
    console_handler.setFormatter(formatter)

    # 将两个 Handler 添加到 Logger（Logger 可以同时拥有多个 Handler）
    logger.addHandler(file_handler)
    logger.addHandler(console_handler)

    return logger


# ====================================================================================
# 类：myObject — 视觉目标物类
# ====================================================================================
class myObject:
    """
    视觉目标物类，封装一个被检测物体的所有属性（颜色、位置、速度、形状等）

    支持两种目标类型：
      - "circle" — 圆形物块（红/绿/蓝色物块、原料盘），使用 HoughCircles 检测
      - "line"   — 场地边缘线，使用 HoughLinesP 检测，用于陀螺仪角度纠正

    核心属性说明：
      - Color_Range     : BGR 颜色阈值范围，用于 cv.inRange() 二值化
      - Pos_List        : 机械臂基座坐标系下的三个关键位置 [物料盘, 原料区, 加工/暂存区]
      - Mixing_Portion  : 林氏通道混合法的 RGB 比例 (kr, kg, kb)，增强特定颜色对比度
      - Velocity        : 目标物在图像平面内的移动速度（像素/采样间隔），用于判定物块是否静止
      - Pos_Filter      : 位置均值滤波器，用于平滑检测噪声
      - TransMatrix     : 透视变换矩阵，用于椭圆识别的梯形校正
    """

    def __init__(self, shape: str, video: Video_Stream,
                 color_range: Optional[List[Union[Tuple, None]]] = None,
                 pos_list: Optional[List[Union[Tuple, None]]] = None,
                 additional_params: Optional[Tuple] = None):
        """
        构造一个视觉目标物对象

        @param shape: 目标物形状类型
               "circle" — 圆形（物块、原料盘），使用 HoughCircles 圆检测
               "line"   — 线条（场地边缘），使用 HoughLinesP 直线检测
        @param video: 视频流对象（Video_Stream），提供帧数据和画面尺寸信息
        @param color_range: BGR 颜色范围列表 [低阈值(3值), 高阈值(3值)]
               例如蓝色物块：[(200, 20, 20), (255, 180, 190)]
                              B: 200~255, G: 20~180, R: 20~190
               设为 None 表示不使用颜色检测（如加工区绿色圆环用通道混合代替）
        @param pos_list: 物块在机械臂基座坐标系下的位置列表，共 3 个元素：
               [0] 物料盘位置 (x, y, z)  — 物块在物料盘上的坐标
               [1] 原料区夹取位置         — 物块在原料盘上的夹取坐标
               [2] 加工/暂存区放置位置    — 物块在加工区或暂存区的放置坐标
               每个元素可以是 None（表示该位置不启用）
               安全校验：x < 150 且 y > 0 时抛出异常（防止物块与机械臂碰撞）
        @param additional_params: 物体额外参数，优先级低于 Detect() 方法的 detail_params：
               - 圆形物块：圆的半径范围 (r_min, r_max)，默认 (100, 200) 像素
               - 场地边缘线：Canny 边缘检测的阈值范围 (th_low, th_high)，默认 (90, 180)
        """
        self.Name = shape  # 目标物形状类型："circle" 或 "line"

        # 位置安全检查：x < 150 且 y > 0 表示物块距离机械臂太近（危险区域）
        if pos_list is not None:
            for pos in pos_list:
                if pos is not None:
                    x, y, z = pos
                    if x < 150 and y > 0:
                        raise ValueError("({})Dangerous position: {}".format(shape, pos))

        # 以下为已注释的旧校验代码（颜色范围/位置列表格式校验，保留以备查）
        # if(color_range!=None):
        #     if(len(color_range)!=2):
        #         raise ValueError("{}: Invalid input".format(shape))
        #     for th in color_range:
        #         if(len(th)!=3):
        #             raise ValueError("{}: (color_range)Invalid input".format(shape))
        #         for th_val in th:
        #             if(th_val<0 or th_val>255):
        #                 raise ValueError("{}: (color_range)Invalid input".format(shape))
        # if(pos_list!=None):
        #     if(len(pos_list)!=3):
        #         raise ValueError("{}: Invalid input".format(shape))
        #     for pos in pos_list:
        #         if(len(pos)!=3):
        #             raise ValueError("{}: (pos_list)Invalid input".format(shape))

        self.Color_Range = color_range  # BGR 颜色阈值范围
        self.Pos_List = pos_list        # 机械臂基座坐标系下的三个关键位置

        # 林氏通道混合法参数 — 通过线性组合 R/G/B 通道增强特定颜色对比度
        # 例如红色物块：(2, 0, -2) → 增强红色 +2，减弱蓝色 -2，绿色不变
        # 结果：红色物块区域变亮，蓝色背景变暗，提高识别率
        self.Mixing_Portion = None

        self.Video = video  # 视频流对象，用于获取帧和画面尺寸

        # ===== 速度计算相关属性 =====
        # 用于检测目标物是否静止（速度接近零说明已达到目标位置）
        self.Phase_Start_Time = time.time()   # 阶段开始时间戳，用于采样间隔计时
        self.Vel_Sample_Interval = 0.1        # 速度采样间隔（秒），默认 100ms 采样一次
        r0, c0 = self.Video.Frame_Shape_Half  # 画面中心坐标（行, 列），即速度计算的初始参考点
        self.Previous_Pos = np.array((c0, r0))  # 前一帧目标物的像素坐标 (c, r)
        self.Velocity = np.array((0, 0))        # 目标物移动速度（像素/采样间隔）

        self.TransMatrix = None  # 透视变换矩阵（3×3），用于椭圆识别的梯形校正，变梯形视角为正视角
        self.Pos_Filter = None   # 位置均值滤波器（Average_Filter），平滑检测噪声
        self.Height = None       # 物体高度（mm），用于码垛计算叠加后的 z 轴位置
        self.Additional_Params = additional_params  # 额外参数（圆半径范围 或 Canny 阈值）

    def Set_Height(self, height: float):
        """
        设置物体高度（mm）
        用途：码垛时通过 stuff_height（每个物块高 70mm）累加计算放置高度
        @param height: 物体高度值（mm）
        """
        self.Height = height

    def Set_Pos_Filter(self, filter: MT.Average_Filter):
        """
        设置位置均值滤波器
        用途：在位置纠正任务中，对视觉检测的坐标进行滑动窗口平滑，减少抖动
        @param filter: Average_Filter 实例（来自 Math_Tools 模块）
        """
        self.Pos_Filter = filter

    def Clear_Velocity(self):
        """
        重置速度信息
        将 Velocity 填充为 100（非零值），防止帧间误差被误判为"物体已静止"
        同时将 Previous_Pos 重置为画面中心，开始新阶段的速度计算
        """
        self.Velocity.fill(100)                    # 填充 100 防止误判静止
        r0, c0 = self.Video.Frame_Shape_Half       # 获取画面中心坐标
        self.Previous_Pos = np.array((c0, r0))     # 重置前一帧为画面中心

    def Get_StuffPlate_Pos(self) -> Tuple[float, float, float]:
        """
        获取物料盘位置（物块在物料盘上的坐标）
        对应 Pos_List[0]
        @返回值: (x, y, z) 物料盘坐标系下的位置（mm）
        """
        return self.Pos_List[0]

    def Get_Material_Pos(self) -> Tuple[float, float, float]:
        """
        获取原料区夹取位置
        对应 Pos_List[1]，即原料盘上物块的夹取坐标
        @返回值: (x, y, z) 机械臂基座坐标系下的原料区夹取位置（mm）
        """
        return self.Pos_List[1]

    def Get_Processing_Pos(self) -> Tuple[float, float, float]:
        """
        获取加工/暂存区放置位置
        对应 Pos_List[2]
        @返回值: (x, y, z) 机械臂基座坐标系下的加工/暂存区位置（mm）
        """
        return self.Pos_List[2]

    def Set_Mixing_Portion(self, portion: Tuple[float, float, float]):
        """
        设置林氏通道混合法的 RGB 混合比例
        原理：对图像的 R/G/B 三个通道做加权求和，生成灰度图
              result = kr * R + kg * G + kb * B
              然后对该灰度图进行 cv.inRange 二值化

        使用场景：当目标物颜色与背景对比度不足时，通过通道混合增强目标物的灰度响应
        例如红色物块 (2, 0, -2)：R 通道×2 - B 通道×2 → 红色区域变亮，蓝色区域变暗

        @param portion: (kr, kg, kb) 三通道混合比例，可为正值（增强）或负值（抑制）
        """
        self.Mixing_Portion = portion

    def Set_TransMatrix(self, ratio: float):
        """
        设置透视变换矩阵（用于椭圆识别的梯形校正）

        背景：摄像头安装在机械臂上，以倾斜角度拍摄物块，圆形物块会呈现为椭圆形
        此方法生成一个 3×3 透视变换矩阵，将梯形图像拉正，使椭圆恢复为圆形

        @param ratio: 顶部边缘缩放比例（0~0.5）
               含义：图像上下边缩进与宽度的比值
               例如 ratio=0.1 时，图像的上下边缘各向内缩进 10% 宽度
        """
        height, width = self.Video.Get_Frame_Shape()  # 获取当前帧的高和宽
        width_decline_half = float(width) * ratio     # 单侧缩进量（像素）

        # 源四边形的四个顶点（原始图像的四个角）
        pts_src = np.array([[0, 0],
                            [0, height - 1],
                            [width - 1, height - 1],
                            [width - 1, 0]], dtype=np.float32)

        # 目标四边形的四个顶点（透视变换后：上下边各向内缩进，形成梯形校正效果）
        # 将原始矩形的上下边缘向内收缩 width_decline_half 像素
        pts_dst = np.array([[width_decline_half, 0],
                            [width_decline_half, height - 1],
                            [width - width_decline_half, height - 1],
                            [width - width_decline_half, 0]], dtype=np.float32)

        # 计算透视变换矩阵（3×3）
        self.TransMatrix = cv.getPerspectiveTransform(pts_src, pts_dst)

    def Detect(self, frame: np.ndarray, use_linAlogrithm: bool = False,
               detail_params: Tuple = None, greyscale_mode=False):
        """
        目标物检测方法 — 在一帧图像中定位目标物并返回其坐标/参数

        支持三种检测模式：
          1. 普通颜色阈值模式（greyscale_mode=False, use_linAlogrithm=False）
             → 使用 cv.inRange() 按 Color_Range 做颜色二值化
          2. 林氏通道混合模式（greyscale_mode=False, use_linAlogrithm=True）
             → 按 Mixing_Portion 加权混合 RGB 通道，再做阈值分割
          3. 灰度模式（greyscale_mode=True）
             → 直接转灰度图（原料区纠正时使用，因为原料盘是白色/浅灰色）

        根据 self.Name 执行不同的形状检测：
          - "circle"  → HoughCircles 圆检测，返回圆心列表
          - "line"    → HoughLinesP 直线检测，返回线段端点列表

        @param frame: BGR 格式的输入图像帧（numpy 数组，shape=(H, W, 3)）
        @param use_linAlogrithm: 是否使用林氏通道混合算法进行二值化，默认 False
        @param detail_params: 形状检测的额外参数，优先级高于 self.Additional_Params：
               - 圆形：圆的半径范围 (r_min, r_max)，默认 (100, 200)
               - 线条：Canny 边缘检测阈值 (th_low, th_high)，默认 (90, 180)
        @param greyscale_mode: 是否开启灰度识别模式（原料区纠正用），默认 False
        @return: 元组 (检测结果列表, 二值化图像)
               - 圆形："circle"  → (List[(c, r)], 二值化图像)
               - 线条："line"    → (List[(pt1, pt2)], 二值化图像)
                 其中 pt1, pt2 是线段的两个端点坐标
                 角度计算：delta = pt2 - pt1
                          angle = np.degrees(np.arctan2(delta[1], delta[0]))
                          注意：角度顺时针为正，与 AGV 陀螺仪定义相反
        """
        # ===== 阶段 1：图像二值化（将彩色图转为二值/灰度图）=====
        frame_thresholded = None

        if greyscale_mode == False:
            # 彩色模式 — 通过颜色阈值或通道混合提取目标物
            if use_linAlogrithm == True and self.Mixing_Portion is not None:
                # 方式 A：林氏通道混合法
                # 分离 BGR 三个通道
                b_, g_, r_ = cv.split(frame)
                # 转为 int16 以防混合后溢出（uint8 范围 0~255，混合可能产生负值或 >255）
                r_ = np.int16(r_)
                b_ = np.int16(b_)
                g_ = np.int16(g_)
                # 获取三通道混合比例
                kr, kg, kb = self.Mixing_Portion
                # 加权求和：result = kr*R + kg*G + kb*B
                frame_mixed = kr * r_ + kg * g_ + kb * b_
                # 裁剪到 [0, 254] 范围（254 而非 255，为后续 threshold 留边界）
                frame_mixed = np.clip(frame_mixed, 0, 254)
                # 将数据类型变回 uint8（OpenCV 要求）
                frame_thresholded = np.array(frame_mixed, dtype=np.uint8)
                # 二次二值化：将灰度值低于 50 的像素清零（防止红蓝色盲，即目标物颜色过暗）
                _, frame_thresholded = cv.threshold(frame_thresholded, 50, 255, cv.THRESH_TOZERO)
            else:
                # 方式 B：普通颜色范围二值化
                # 将 BGR 图像中落在 [Color_Range[0], Color_Range[1]] 内的像素设为 255（白色），其余为 0（黑色）
                if self.Color_Range is not None and self.Color_Range[0] is not None and self.Color_Range[1] is not None:
                    lowerb = np.array(self.Color_Range[0])
                    upperb = np.array(self.Color_Range[1])
                    frame_thresholded = cv.inRange(frame, lowerb, upperb)
                else:
                    # 未设置颜色范围时，降级为灰度模式
                    frame_thresholded = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
        else:
            # 灰度模式 — 直接转灰度图（用于原料盘等白色/灰色目标）
            frame_thresholded = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)

        # ===== 阶段 2：形状检测 =====
        if self.Name == "circle":
            # ---------- 圆形物块检测 ----------
            # 预处理：中值滤波（去椒盐噪声）+ 高斯滤波（平滑）
            frame_thresholded = cv.medianBlur(frame_thresholded, 3)       # 3×3 中值滤波
            frame_thresholded = cv.GaussianBlur(frame_thresholded, (17, 19), 0)  # 17×19 高斯核，标准差自动

            circle_centroid_list = []  # 存储检测到的圆心坐标列表

            # 确定半径范围参数（优先级：detail_params > Additional_Params > 默认值）
            if detail_params is None:
                if self.Additional_Params is None:
                    detail_params = (100, 200)  # 默认圆半径范围 100~200 像素
                else:
                    detail_params = self.Additional_Params
            minR, maxR = detail_params  # 最小半径、最大半径

            # HoughCircles 霍夫圆检测
            # 参数说明：
            #   cv.HOUGH_GRADIENT — 基于梯度的霍夫变换
            #   1                 — 输入图像与累加器分辨率比值（1=同分辨率）
            #   300               — 两个圆心之间的最小距离（像素）
            #   param1=20         — Canny 高阈值（低阈值为其一半）
            #   param2=50         — 累加器阈值（越小检出越多假圆）
            circles = cv.HoughCircles(frame_thresholded, cv.HOUGH_GRADIENT, 1, 300,
                                      param1=20, param2=50, minRadius=minR, maxRadius=maxR)

            try:
                # 遍历每个检测到的圆
                for circle in circles[0, :]:
                    c, r, rou = circle  # 圆心列坐标(c), 行坐标(r), 半径(rou)
                    centroid = np.array((c, r))  # 圆心坐标

                    # 速度采样 — 按 Vel_Sample_Interval 间隔计算目标物移动速度
                    current_time = time.time()
                    if current_time - self.Phase_Start_Time >= self.Vel_Sample_Interval:
                        # 速度 = 当前位置 - 前一帧位置（像素/采样间隔）
                        self.Velocity = centroid - self.Previous_Pos
                        self.Previous_Pos = centroid  # 更新前一帧位置
                        self.Phase_Start_Time = current_time  # 更新时间戳

                    vel = self.Velocity  # 当前速度
                    circle_centroid_list.append(centroid)  # 记录圆心坐标

                    # ---- 在原始图像帧上绘制检测标记 ----
                    # 标注文本：圆心像素坐标
                    annote_text = "pos:({},{})".format(c, r)
                    centroid = np.around(centroid).astype(int)  # 四舍五入取整
                    rou = int(round(rou))  # 半径取整

                    # 绘制圆形轮廓（黑色，线宽 2px）
                    cv.circle(frame, tuple(centroid), rou, (0, 0, 0), 2)
                    # 在圆心右上方标注位置文字
                    text_offset = np.array((rou - 25, -rou + 5))
                    text_pos = (centroid + text_offset).astype(int)
                    frame = cv.putText(frame, annote_text, tuple(text_pos.tolist()), cv.FONT_HERSHEY_SIMPLEX,
                                       0.6, (0, 0, 0), 2)
                    # 在位置文字下方标注速度文字
                    annote_text = "vel:({},{})".format(vel[0], vel[1])
                    text_pos[1] += 25  # 向下偏移 25 像素（避免与位置文字重叠）
                    frame = cv.putText(frame, annote_text, tuple(text_pos.tolist()), cv.FONT_HERSHEY_SIMPLEX,
                                       0.6, (0, 0, 0), 2)
            except TypeError:
                # circles 为 None（未检测到任何圆）时，HoughCircles 返回 None
                # 遍历 None 会触发 TypeError，此处静默跳过
                pass

            return circle_centroid_list, frame_thresholded

        elif self.Name == "line":
            # ---------- 场地边缘线检测 ----------
            point_angle_list = []  # 存储检测到的线段端点列表 [(pt1, pt2), ...]

            # 确定 Canny 阈值参数（优先级同圆检测）
            if detail_params is None:
                if self.Additional_Params is None:
                    detail_params = (90, 180)  # 默认 Canny 阈值：低 90，高 180
                else:
                    detail_params = self.Additional_Params
            th_l, th_h = detail_params  # Canny 低阈值、高阈值

            # Canny 边缘检测 — 提取图像中的边缘
            frame_thresholded = cv.Canny(frame_thresholded, th_l, th_h)

            # HoughLinesP 概率霍夫直线检测
            # 参数说明：
            #   1                        — 距离分辨率（像素）
            #   math.radians(1)          — 角度分辨率（1° 转弧度）
            #   140                      — 累加器阈值（越小编越多短线）
            #   minLineLength=200        — 线段最小长度（像素）
            #   maxLineGap=800           — 线段间最大允许间隔（像素），用于合并断裂的线段
            lines = cv.HoughLinesP(frame_thresholded, 1, math.radians(1), 140,
                                   minLineLength=200, maxLineGap=800)

            try:
                for line in lines:
                    print("line={}".format(line))  # 调试输出，打印每条检测到的线段
                    pts = line[0]                  # 每条线是一条[[x1,y1,x2,y2]]的数组
                    pt1 = np.array(pts[:2])        # 起点坐标 (x1, y1)
                    pt2 = np.array(pts[2:])        # 终点坐标 (x2, y2)
                    point_angle_list.append((pt1, pt2))
            except TypeError:
                # lines 为 None（未检测到任何线段）时静默跳过
                pass

            return point_angle_list, frame_thresholded


# ====================================================================================
# 枚举：Correction_PosDef — 位置纠正区域定义
# ====================================================================================
class Correction_PosDef(Enum):
    """
    位置纠正区域枚举，用于 Pos_Correction_Func 中区分不同场地区域
    不同区域使用不同的纠正参数（步长、死区、角度目标等）

    枚举值说明：
      - Material   (0x00) : 原料区 — 纠正原料盘附近的位置偏差
      - Processing (0x01) : 加工区 — 纠正加工区位置 + 角度双重偏差
      - Storage    (0x02) : 暂存区 — 与加工区结构相同，但角度目标不同（91°~93° 而非 -179°~-177°）
    """
    Material = (0x00, "原料区位置纠正")
    Processing = (0x01, "加工区位置/角度纠正")
    Storage = (0x02, "暂存区位置/角度纠正")


# ====================================================================================
# 类：MissionDef — 普通任务定义类（非时变任务）
# ====================================================================================
class MissionDef():
    """
    普通（非时变）任务定义类

    功能：封装一个子任务的名称、执行函数、参数列表和运行状态标志位
    每个子任务内部可以有多阶段（Stage），通过 self.Stage_Flag 控制阶段切换

    适用场景：
      - 待机（Standby）
      - 扫码（Scan_QRcode）
      - 位置纠正（Pos_Correction）
      - 夹取/放置/码垛（Picking, PickAndPlace, Storage_Place）
      - 视频帧捕获/标记/保存（常驻子任务）

    与 MissionDef_t 的区别：MissionDef 的参数在任务执行期间不变，
      而 MissionDef_t 额外包含 Time_List，用于描述每个阶段的时间长度（时变）
    """

    def __init__(self, name: str,
                 run_func: Callable[..., Any],
                 para_list: List[Any] = [[]],
                 verbose_flag: bool = False):
        """
        构造一个任务定义对象

        @param name: 任务名称（字符串），用于日志输出和调试
              例如 "待机", "扫码", "原料区纠正"
        @param run_func: 任务运行函数，签名为 func(self: MissionDef) -> None
              函数内部通过 self.Para_List[self.Stage_Flag] 获取当前阶段参数
              通过 self.Change_Stage() 切换阶段，通过 self.End() 结束任务
        @param para_list: 参数列表，外层元素对应任务阶段（Stage）
              例如单阶段任务：[[True, 0]]          — 1 个阶段，参数为 [True, 0]
              例如三阶段任务：[[-100,0,0], [0,400,0], [0,50,0]]  — 3 个阶段
              Run_func 内部通过 self.Para_List[self.Stage_Flag] 索引获取当前阶段参数
              注意：个别任务中索引不一定与 Stage_Flag 同步（如跳过某阶段），注意甄别
        @param verbose_flag: 是否启用详细日志输出
              True  — 任务就绪和结束时打印日志
              False — 静默运行（减少日志量，推荐生产环境使用）
        """
        # ===== 任务基本属性 =====
        self.Name = name                  # 任务名称（字符串）
        self.Run_func = run_func          # 任务运行函数（回调），由框架每帧调用

        # ===== 运行状态标志 =====
        self.Stage_Flag = np.uint8(0)     # 当前阶段号（从 0 开始），uint8 类型防止负数
        self.End_Flag = False             # 任务结束标志，True 表示任务已完成
        self.Start_Time = None            # 任务开始时间戳（秒），在 Reset() 时赋值
        self.Phase_Start_Time = None      # 当前阶段开始时间戳（秒），用于阶段超时判断

        # ===== 配置属性 =====
        self.Para_List = para_list        # 阶段参数列表
        self.Verbose_Flag = verbose_flag  # 详细日志开关
        self.Logger = None                # 日志记录器（Logger 对象），由 MissionManager 注入
        self.Trigger_Flag = False         # 触发标志位（用于常驻子任务的条件触发）
        self.Callback_Func = None         # 回调函数（任务结束后自动调用，如释放资源）
        self.Callback_Output = None       # 回调执行后输出的提示信息
        self.Video: Video_Stream = None   # 视频流对象（由 MissionManager 注入）

    def Set_VideoStream(self, video_stream: Video_Stream):
        """
        注入视频流对象
        由 MissionManager 在子任务初始化时调用
        @param video_stream: Video_Stream 实例
        """
        self.Video = video_stream

    def Set_Callback(self, callback_func: Callable[..., Any],
                     output: str = "Callback Executed"):
        """
        设置任务结束后的回调函数

        典型用途：
          - Frame_Capture 的回调释放 cv2.VideoCapture 资源
          - Frame_Save 的回调释放 cv2.VideoWriter 资源
          - Rawmaterial_Go_Home 的回调设置回家位置补偿

        @param callback_func: 回调函数，签名为 func(mission: MissionDef) -> None
        @param output: 回调执行后输出的日志信息（默认 "Callback Executed"）
        """
        self.Callback_Func = callback_func
        self.Callback_Output = output

    def Set_Logger(self, mission_logger: Logger):
        """
        注入日志记录器
        由 MissionManager 在子任务初始化时调用
        @param mission_logger: Python logging.Logger 实例
        """
        self.Logger = mission_logger

    def Change_Stage(self, stage: np.uint8 = None):
        """
        切换任务阶段（状态转移）

        两种模式：
          1. 递增模式（stage=None，默认）：Stage_Flag += 1，顺序进入下一阶段
             适用于大多数按序执行的任务
          2. 跳转模式（stage 指定值）：Stage_Flag = stage，直接跳转到指定阶段
             适用于异常处理（如原料区纠正失败时跳到 Stage=101 执行备用策略）

        @param stage: 目标阶段号，None 表示自动递增
        """
        if stage is None:
            self.Stage_Flag = np.uint8(self.Stage_Flag + 1)  # 自动递增到下一阶段
        else:
            self.Stage_Flag = np.uint8(stage)                 # 跳转到指定阶段

    def Output(self, output_str: str, output_level: int = DEBUG):
        """
        输出任务信息（通过 Logger 或 print）

        使用建议：
          1. DEBUG — 输出详细的调试信息（每帧循环中的变量值等）
          2. INFO  — 输出重要的阶段性信息（任务就绪、结束、阶段切换等）
          3. WARNING/ERROR/CRITICAL — 异常和错误信息

        @param output_str: 要输出的信息字符串
        @param output_level: 日志级别，可选值 [DEBUG, INFO, WARNING, ERROR, CRITICAL]，默认 DEBUG
        """
        if self.Logger is not None:
            self.Logger.log(output_level, output_str)  # 通过 Logger 输出
        else:
            print(output_str)                           # Logger 未注入时回退到 print

    def Reset(self):
        """
        重置任务状态（准备重新执行）

        关键操作：
          1. Stage_Flag 重置为 0 — 从第一阶段开始
          2. End_Flag 置为 False — 清除结束标志
          3. Start_Time 记录当前时间 — 用于计算任务总耗时

        注意事项：
          复用任务时必须先调用 Reset()，否则 Stage_Flag 可能停留在上次执行结束时的值，
          导致任务状态混乱、跳过某些阶段
        """
        self.Change_Stage(0)           # 重置阶段号为 0（从头开始）
        self.End_Flag = False          # 清除结束标志
        self.Start_Time = time.time()  # 记录任务开始时间
        if self.Verbose_Flag == True:
            self.Output("Mission({}) Ready".format(self.Name), INFO)

    def End(self, callback_flag: bool = True) -> float:
        """
        结束当前任务

        执行流程：
          1. 设置 End_Flag = True（通知框架本任务已结束）
          2. 如果 callback_flag=True 且 Callback_Func 已设置 → 执行回调函数
          3. 计算任务运行时长（含回调执行时间）
          4. 如果 Verbose_Flag=True → 输出结束日志

        @param callback_flag: 是否执行回调函数，默认 True
              建议在出现错误而强制结束时设为 False（需要释放资源的情况除外）
              例如 MissionManager.Error_Handler() 中调用 self.End(False) 跳过回调
        @returns: mission_duration — 任务运行时长（秒），含回调执行时间
              如果任务尚未初始化（Start_Time=None），返回 0.0

        使用建议：
          在 Run_func() 的最后阶段手动调用 self.End() 以正常结束任务；
          任务运行出错时 Run() 方法会自动捕获异常，无需手动调用。
        """
        self.End_Flag = True  # 标记任务结束

        # 执行回调函数（如释放硬件资源、写入补偿值等）
        if callback_flag == True:
            if self.Callback_Func is not None:
                self.Callback_Func(self)  # 调用回调，传入 self 以便回调访问任务属性
                self.Output("Mission({}) {}".format(self.Name, self.Callback_Output), INFO)

        # 计算任务运行时长
        if self.Start_Time is not None:
            mission_duration = time.time() - self.Start_Time  # 正常计算时长
        else:
            mission_duration = 0.0  # 防止未初始化就结束的边界情况

        # 输出结束日志（含耗时）
        if self.Verbose_Flag == True:
            self.Output("Mission({}) End, Duration(s):{}".format(self.Name, mission_duration), INFO)

        return mission_duration  # 返回任务耗时，供上层统计分析

    def Run(self) -> bool:
        """
        运行任务一帧（每帧调用一次）

        执行流程：
          1. 调用 self.Run_func(self) — 执行当前阶段的任务逻辑
             Run_func 内部通过 self.Para_List[self.Stage_Flag] 读取参数
             通过 self.Change_Stage() 切换阶段，通过 self.End() 结束任务
          2. 返回 self.End_Flag — 告知调用者任务是否已结束

        异常处理：
          如果 Run_func 抛出任何异常，捕获后：
          - 打印完整的错误调用栈（traceback）
          - 返回 None（而非 True/False），表示任务运行出错
          - 上层（MissionManager）检测到 None 后进入 Error_Handler

        @returns: 三种可能的返回值：
          - True  — 任务正常结束，可以切换到下一个子任务
          - False — 任务尚未结束，下一帧继续调用 Run()
          - None  — 任务运行出错，需要进入错误处理流程
        """
        try:
            self.Run_func(self)       # 执行任务函数，传入 self 以便访问参数/状态/日志
            return self.End_Flag       # 返回结束标志
        except Exception as e:
            # 捕获所有异常，记录完整调用栈
            tb = traceback.format_exc()
            self.Output("Mission({}) Run Error\n{}".format(self.Name, tb), ERROR)
            # self.End(False)  # 已注释：出错后由 MissionManager 统一处理，不在此处结束
            return None  # 返回 None 表示出错了

    def Run_Triggered_By(self, condition) -> bool:
        """
        条件触发运行模式 — 满足条件后才初始化并启动任务

        工作流程：
          1. 首次满足条件（condition=True 且 Trigger_Flag=False）：
             → 设置 Trigger_Flag=True，调用 Reset() 初始化任务
          2. 之后每帧（Trigger_Flag=True）：
             → 正常调用 Run() 执行任务逻辑
          3. 如果 Run() 返回 None（出错）：
             → error_flag 置为 True，通知上层错误

        使用场景：
          常驻子任务（Frame_Save）通过此方法实现"条件录像"功能：
          - 在待机阶段不录像（condition=False）
          - 进入出发阶段后开始录像（condition 变为 True → 触发初始化）
          - 之后持续录像直到任务结束

        @param condition: 触发条件（bool），首次为 True 时初始化任务
        @returns: error_flag — True 表示任务运行出错
        """
        error_flag = False
        if self.Trigger_Flag == False:
            # 尚未触发：检查条件
            if condition == True:
                self.Trigger_Flag = True  # 标记已触发
                self.Reset()              # 初始化任务
        else:
            # 已触发：正常运行
            if self.Run() == None:
                error_flag = True  # 运行出错，设置错误标志
        return error_flag


# ====================================================================================
# 类：MissionDef_t — 时变任务定义类（继承 MissionDef）
# ====================================================================================
class MissionDef_t(MissionDef):
    """
    时变任务定义类，继承自 MissionDef

    与父类的唯一区别：额外包含一个 Time_List 属性
    Time_List 的长度与 Para_List 一致，第 i 个元素表示第 i 段的持续时长（秒）

    适用场景（所有 AGV 行走任务）：
      - 启停区出发（Departure）          — 3 段，时间 [1.6, 1.2, 0.1]
      - 扫码区→原料区（QRcode_2_RawMaterial）— 1 段，时间 [1.16]
      - 原料区→加工区（RawMaterial_2_Processing）— 5 段，时间 [0.5, 1.02, 2.55, 1.05, 1.1]
      - 加工区→暂存区（Processing_2_Storage）   — 3 段，时间 [1.6, 1.05, 0.9]
      - 暂存区→启停区（Storage_Go_Home）        — 4 段，时间 [2.2, 1.07, 3.7, 0.85]
      - 原料区→启停区（Rawmaterial_Go_Home）     — 3 段，时间 [0.7, 3.2, 0.8]

    不适用场景：
      - 位置纠正、夹取放置、扫码等任务 — 这些任务不需要固定时长，用普通 MissionDef
    """

    def __init__(self, name: str,
                 run_func: Callable[..., Any],
                 para_list: List[Any] = [[]],
                 time_list: List[float] = [],
                 verbose_flag: bool = False):
        """
        构造一个时变任务定义对象

        @param name: 任务名称（字符串）
        @param run_func: 任务运行函数（回调）
        @param para_list: 段参数列表（同 MissionDef）
              例如 Departure：[[-100, 0, 0], [0, 400, 0], [0, 50, 0]]
        @param time_list: 段时长列表（秒），长度应与 para_list 一致
              例如 Departure：[1.6, 1.2, 0.1]  — 第 1 段持续 1.6s，第 2 段 1.2s，第 3 段 0.1s
              Run_func 内部通过 self.Time_List[self.Stage_Flag] 获取当前段的持续时长
        @param verbose_flag: 是否启用详细日志
        """
        # 调用父类构造函数初始化基本属性
        super().__init__(name, run_func, para_list, verbose_flag)
        # 新增属性：每段行走的持续时长列表
        self.Time_List = time_list


# ====================================================================================
# 类：MissionManager — 任务管理器（两级分层状态机）
# ====================================================================================
class MissionManager(MissionDef):
    """
    任务管理器 — 两级分层状态机，调度多个子任务按序执行

    重要：MissionManager 本身也是 MissionDef 的子类，因此它也有 Stage_Flag、Run() 等方法。
    这使得 MissionManager 可以像普通任务一样被嵌入到更大的框架中（组合模式）。

    架构概览：
    ┌─────────────────────────────────────────────────────────┐
    │                     MissionManager                       │
    │  Stage_Flag: 0~21 (22 个子任务)                          │
    │                                                          │
    │  ┌──────────┐  ┌──────────┐  ┌──────────┐              │
    │  │ Standby  │→│Departure │→│Scan_QR   │→ ... → Home   │
    │  │ Stage:   │ │Stage:    │ │Stage:    │              │
    │  │ 0→1→2    │ │0→1→2→3→4│ │0         │              │
    │  └──────────┘  └──────────┘  └──────────┘              │
    │                                                          │
    │  常驻并行任务（始终运行，不受主流程切换影响）:             │
    │  ┌─────────────────────────────────────────────────┐    │
    │  │ Frame_Capture | Frame_Mark_Display | Frame_Save │    │
    │  └─────────────────────────────────────────────────┘    │
    └─────────────────────────────────────────────────────────┘
    """

    def __init__(self, mission_list: List[Union[MissionDef, MissionDef_t]],
                 para_list: List[Any] = [[]],
                 verbose_flag: bool = False,
                 num_mission: np.uint8 = 0):
        """
        构造任务管理器

        @param mission_list: 子任务列表，包含 MissionDef 和 MissionDef_t 对象的混合列表
              元素按执行顺序排列（22 个主流程子任务）
              例如：[Standby, Departure, Scan_QRcode, ... , Home_Pos_Correction]
        @param para_list: 任务管理器自身的参数列表（预留，目前存储全局参数）
              在 main.py 中传入 [[0, 0, 1]]，用于控制录像开启时机
        @param verbose_flag: 是否输出详细日志
        @param num_mission: 实际要执行的子任务数量（从 1 开始计数）
              若为 0（默认值）→ 自动取 len(mission_list)
              若指定值     → 只执行前 num_mission 个子任务（可用于部分测试）
        """
        # 父类构造：任务管理器名称为 "MissionManager"，无 Run_func（自己实现了 Run()）
        super().__init__("MissionManager", None, para_list, verbose_flag)

        self.Mission_List = mission_list  # 子任务列表

        # 确定任务总量
        if num_mission == 0:
            self.Num_Mission = len(mission_list)  # 自动获取（全部 22 个）
        else:
            self.Num_Mission = num_mission        # 手动指定（部分测试用）

        self.Submission_Reset_Flag = True  # 子任务重置标志：
        #   True  → 下次 Run() 时将初始化（Reset）当前子任务
        #   False → 正常执行当前子任务

        self.Permanent_Mission_LIst = []   # 常驻子任务列表（如视频帧捕获/标记/保存）
        self.Trigger_Func_List = []        # 常驻子任务的触发条件函数列表

    def Set_Permanent_Mission(self,
                              mission_list: List[Union[MissionDef, MissionDef_t]] = [],
                              trigger_func_list: List[Callable[..., Any]] = [],
                              num_mission: np.uint8 = 2):
        """
        设置常驻子任务及其触发条件函数

        常驻子任务的特点：
          - 在整个任务流中持续并行运行，不受主流程子任务切换影响
          - 通过触发条件函数控制激活/暂停
          - 例如：Frame_Capture 和 Frame_Mark_Display 始终运行，
                  Frame_Save 只在出发后才开始录像

        @param mission_list: 常驻子任务列表
              例如：[Frame_Capture, Frame_Mark_Display, Frame_Save]
        @param trigger_func_list: 触发条件函数列表，最多 2 个：
              [0] — 在主流程子任务之前执行的常驻任务触发函数
              [1] — 在主流程子任务之后执行的常驻任务触发函数
              每个函数的签名为 func(manager: MissionManager) -> bool
              返回 True 表示出错
        @param num_mission: 常驻子任务最大数量，默认 2（实际传入 3 个，此校验被绕过）

        注意事项：
          方法名中的 "Permanent" 拼写有误（漏了 n），但保持与调用方一致不做修改
        """
        self.Permanent_Mission_LIst = mission_list

        # 校验常驻子任务数量
        if len(self.Permanent_Mission_LIst) > num_mission:
            self.Output("Mission({}): More than {} permanent subtasks"
                        .format(self.Name, num_mission), ERROR)
            self.End()  # 超量则直接结束
            return

        self.Trigger_Func_List = trigger_func_list

        # 校验触发函数数量（最多 2 个）
        if len(self.Trigger_Func_List) > 2:
            self.Output("Mission({}): More than 2 trigger functions"
                        .format(self.Name), ERROR)
            self.End()
            return

    def Error_Handler(self, mission_code: np.uint8 = 255):
        """
        子任务错误处理

        错误分级策略：
          1. 如果是"原料区纠正"任务出错（mission_code 指向该任务）：
             → 将该子任务的 Stage_Flag 强制设为 101（备用纠正策略）
             → 不终止整个流程，给一次重试机会
          2. 如果是其他任务出错：
             → 直接调用 self.End(False) 终止所有任务
             → callback_flag=False 表示跳过回调（不释放资源，方便排查）
          3. 如果 mission_code=255（默认值，表示未知来源错误）：
             → 直接终止所有任务

        @param mission_code: 出错的子任务索引（在 Mission_List 中的位置）
               默认值 255 表示"未知来源"
        """
        error_mission_code = np.uint8(mission_code)

        if error_mission_code != 255:
            # 已知来源的错误
            error_mission = self.Mission_List[error_mission_code]
            if error_mission.Name == "原料区纠正":
                # 原料区纠正特殊处理：跳转到 Stage=101 执行备用纠正逻辑
                error_mission.Change_Stage(101)
            else:
                self.End(False)  # 其他任务出错：直接终止全部流程
        else:
            self.End()  # 未知来源错误：终止全部流程

    def Run(self):
        """
        任务管理器主循环 — 每帧调用一次

        执行顺序（严格按以下 5 个步骤）：
        ┌─────────────────────────────────────────────────────┐
        │ Step 1: 执行第一组常驻子任务（Frame_Capture）       │
        │         通过 Trigger_Func_List[0] 控制触发条件      │
        │         ↓ 若出错 → Error_Handler → 结束             │
        │                                                     │
        │ Step 2: 检查 End_Flag（可能在 Step1 中已结束）       │
        │         ↓ 若已结束 → return True                    │
        │                                                     │
        │ Step 3: 执行当前主流程子任务                         │
        │         若 Submission_Reset_Flag=True  → Reset()    │
        │         若 Submission_Reset_Flag=False → Run()      │
        │         Run() 返回 True  → Stage_Flag +1, 初始化下一│
        │         Run() 返回 None  → Error_Handler            │
        │         ↓ 若所有任务完成 → End()                    │
        │                                                     │
        │ Step 4: 执行第二组常驻子任务（Frame_Mark_Display,   │
        │         Frame_Save）                                │
        │         通过 Trigger_Func_List[1] 控制触发条件      │
        │         ↓ 若出错 → Error_Handler → 结束             │
        │                                                     │
        │ Step 5: 返回 End_Flag 给外部 while 循环              │
        └─────────────────────────────────────────────────────┘

        @returns: bool — True 表示全部任务已完成，外部循环应退出
        """
        # ===== Step 1：执行第一组常驻子任务（在主流任务之前）=====
        # 典型用途：Frame_Capture — 先捕获新一帧，后续视觉任务才能使用
        p_error_flag = False
        if len(self.Permanent_Mission_LIst) > 0:
            # 调用第一个触发函数（如 Frame_Capture_Trigger）
            # 该函数内部会检查 Trigger_Flag 并调用子任务的 Run_Triggered_By()
            p_error_flag = (self.Trigger_Func_List[0])(self)

        if p_error_flag == True:
            self.Error_Handler()  # 常驻任务出错，终止流程

        if self.End_Flag == True:
            return True  # 已结束，通知外部退出

        # ===== Step 2：执行当前主流程子任务 =====
        mission_code = self.Stage_Flag  # 当前子任务的索引（0~21）

        if self.Submission_Reset_Flag == True:
            # --- 状态：需要初始化当前子任务 ---
            # 注入 Logger 和 VideoStream（从 MissionManager 传递给子任务）
            if self.Logger is not None:
                self.Mission_List[mission_code].Set_Logger(self.Logger)
                self.Mission_List[mission_code].Set_VideoStream(self.Video)
            # 重置子任务状态（Stage_Flag=0, End_Flag=False, Start_Time 记录）
            self.Submission_Reset_Flag = False
            self.Mission_List[mission_code].Reset()
        else:
            # --- 状态：正常运行当前子任务 ---
            end_flag = self.Mission_List[mission_code].Run()

            if end_flag == True:
                # 子任务正常结束 → 准备切换到下一个
                self.Submission_Reset_Flag = True           # 下次 Run() 将初始化新任务
                self.Change_Stage(mission_code + 1)         # Stage_Flag 递增
            elif end_flag == None:
                # 子任务运行出错 → 进入错误处理
                self.Error_Handler(mission_code)

        # 检查是否所有主流程任务都已完成
        if self.Stage_Flag >= self.Num_Mission:
            self.End()  # 全部完成，触发结束流程

        if self.End_Flag == True:
            return True  # 通知外部退出

        # ===== Step 3：执行第二组常驻子任务（在主流任务之后）=====
        # 典型用途：Frame_Mark_Display（在帧上叠加标记并显示窗口）
        #          Frame_Save（将标记后的帧写入视频文件）
        if len(self.Permanent_Mission_LIst) > 1:
            # 调用第二个触发函数（如 Frame_Mark_Save_Trigger）
            p_error_flag = (self.Trigger_Func_List[1])(self)

        if p_error_flag == True:
            self.Error_Handler()  # 常驻任务出错，终止流程

        return self.End_Flag  # 返回当前结束状态

    def End(self, callback_flag: bool = True) -> float:
        """
        结束任务管理器（覆盖父类方法）

        与父类相比，增加了以下步骤：
          遍历所有常驻子任务，正常调用其 End() 方法
          目的：
            1. 获取每个常驻子任务的运行时间（用于统计分析）
            2. 触发行回调函数（释放 cv2.VideoCapture/VideoWriter 等硬件资源）
            3. 无论 MissionManager 是正常结束还是异常结束，都保证资源得到释放

        @param callback_flag: 是否执行回调（传递给父类）
        @returns: 任务管理器运行总时长（秒）
        """
        # 先结束所有常驻子任务（释放资源）
        for mission in self.Permanent_Mission_LIst:
            mission.End()  # 每个常驻子任务正常结束并执行自己的回调

        # 再调用父类 End() 结束任务管理器自身
        return super().End(callback_flag)