"""
MaixVision 赛题一~六 — 完整视觉任务框架 (MaixCAM Python)

架构：
  - EDC_Vision_System 类封装全部硬件/模型/任务逻辑
  - 模型在循环外初始化（__init__ 阶段加载）
  - 主循环根据 STM32 发来的 current_task 切换处理函数
  - 非阻塞串口接收 + 10Hz 限频发送

10字节协议 v2（发送给 STM32）：
  [0] 0x55 帧头1
  [1] 0xAA 帧头2
  [2] CMD   (当前赛题号 0x01~0x06)
  [3] Digit (1~8, 无则 0)
  [4] Color (1红/2绿/3蓝/4黄, 无则 0)
  [5] Shape (1圆/2三角/3方, 无则 0)
  [6] X     (目标中心 X, 映射到 0~255)
  [7] Y     (目标中心 Y, 映射到 0~255)
  [8] CRC   ((byte[2]+...+byte[7]) & 0xFF)
  [9] 0x0A 帧尾

模型类别 (13类)：monkey, tiger, peacock, wolf, elephant, digit_1~8
"""

from maix import app, camera, display, image, nn, time

# ==== 串口通信依赖 ====
import serial
import struct

# ==== 传统视觉依赖（赛题二 OpenCV 实现） ====
import cv2
import numpy as np
import math

# BFS 队列
from collections import deque


# =============================================================================
# 配置常量
# =============================================================================

# --- 模型 ---
MODEL_PATH = "/root/models/target_detector/detector.mud"           # 13类二合一模型 (赛题一~四)
HEAD_MODEL_PATH = "/root/models/head_detector/head_detector.mud"   # 动物头部识别模型 (赛题五)
INPUT_WIDTH = 320
INPUT_HEIGHT = 320
HEAD_INPUT_WIDTH = 448    # head 模型宽（不同于主模型 320）
HEAD_INPUT_HEIGHT = 320   # head 模型高

# --- 检测阈值 ---
CONF_TH = 0.35
IOU_TH = 0.45

# --- 后处理过滤 ---
MAX_OBJECTS = 20
MAX_AREA_RATIO = 1.0 / 3.0
MAX_ASPECT_RATIO = 4.0

# --- 摄像头 ---
CAMERA_FPS = 60

cam=camera.Camera(640,480)


# --- 串口 ---
SERIAL_PORT = "/dev/ttyS1"
SERIAL_BAUD = 115200
SERIAL_TIMEOUT = 0.01            # 10ms 超时，保证非阻塞读取

# --- 发送限频 ---
SEND_INTERVAL_MS = 100           # 10Hz

# --- 类别定义 ---
ANIMAL_CLASS_START = 0           # monkey=0
ANIMAL_CLASS_END   = 4           # elephant=4
DIGIT_CLASS_START  = 5           # digit_1=5
DIGIT_CLASS_END    = 12          # digit_8=12
CLASS_NAMES = [
    "monkey", "tiger", "peacock", "wolf", "elephant",
    "digit_1", "digit_2", "digit_3", "digit_4",
    "digit_5", "digit_6", "digit_7", "digit_8",
]

# =============================================================================
# 赛题六：迷宫求解常量（移植自 newmain.py）
# =============================================================================

T6_BLACK_TH = 95                     # 黑色墙壁灰度阈值
T6_SAFE_MARGIN_FAR = 2               # 迷宫较远时安全边界
T6_SAFE_MARGIN_MID = 3               # 中等距离安全边界
T6_SAFE_MARGIN_NEAR = 6              # 迷宫较近时安全边界
T6_ROI_RADIUS = 100                  # 白化掩膜半径（防背景黑线干扰）
T6_WAYPOINT_STEP =4                 # 路点降采样步长
T6_GOAL_TOL = 3                      # BFS 终点容差 (px)

# 外环缺口检测参数
T6_ANGLE_STEP = 2                    # 角度扫描步长 (deg)
T6_OUTER_BAND_IN_RATIO = 0.18        # 外环检测径向向内比例
T6_OUTER_BAND_OUT_RATIO = 0.02       # 外环检测径向向外比例
T6_GAP_BLACK_RATIO_TH = 0.25         # 黑色占比低于此值视为缺口
T6_GAP_MIN_DEG = 8                   # 最小缺口角度
T6_GAP_MAX_DEG = 80                  # 最大缺口角度

# 起点位置参数
T6_START_OUT_OFFSET_RATIO = 0.03     # 显示起点偏外圆比例
T6_START_IN_MIN_RATIO = 0.07         # BFS 起点向内最小比例
T6_START_IN_MAX_RATIO = 0.32         # BFS 起点向内最大比例

# 中心终点搜索参数
T6_CENTER_SEARCH_RATIO = 0.36
T6_CENTER_SEARCH_MIN = 24
T6_CENTER_SEARCH_MAX = 65
T6_CENTER_COMPONENT_MIN_AREA = 12

# 迷宫外框半径合理范围
T6_MIN_R = 35
T6_MAX_R = 175
T6_R_EST_EXTRA = 4

# 连通域过滤
T6_BLACK_COMPONENT_MIN_AREA = 50
T6_BORDER_IGNORE = 4
T6_SKINNY_RATIO = 4.5

# 迷宫 ROI 收缩
T6_ROI_SHRINK_MIN = 3
T6_ROI_SHRINK_MAX = 8

# 黑色像素太少则认为没有识别到迷宫
T6_MIN_BLACK_PIXELS = 1200

# 方向表
T6_DIR4 = [(-1, 0), (1, 0), (0, -1), (0, 1)]
T6_DIR8 = [(-1, 0), (1, 0), (0, -1), (0, 1),
           (-1, -1), (1, -1), (-1, 1), (1, 1)]

# BFS 路径简化步长
T6_PATH_STEP = 8


# =============================================================================
# OpenCV HSV 颜色阈值（H:0~179, S:0~255, V:0~255）
#
# 调节指南：
#   颜色偏暗 → 降低 V_min（如从 50 降到 30）
#   颜色偏亮/发白 → 降低 S_min（如从 50 降到 30）
#   误识别其他颜色 → 缩窄 H 范围（如绿从 35~85 缩到 40~75）
#   红色漏检 → 扩大两侧 H 范围（如 0~15 和 155~179）
#
# 验证方法：在 PC 上用同一灯光条件拍摄标定板，
# 用 cv2.cvtColor → cv2.inRange 验证掩膜覆盖情况。
# =============================================================================

COLOR_RANGES = {
    # 红色：HSV 色相环绕 0°，需要两个区间
    1: {  # RED
        "name": "RED",
        "ranges": [
            {"low": (0,   50, 50), "high": (10,  255, 255)},
            {"low": (160, 50, 50), "high": (179, 255, 255)},
        ],
        "draw_color": (0, 0, 255),  # BGR Red
    },
    2: {  # GREEN
        "name": "GREEN",
        "ranges": [
            {"low": (35, 50, 50), "high": (85, 255, 255)},
        ],
        "draw_color": (0, 255, 0),  # BGR Green
    },
    3: {  # BLUE
        "name": "BLUE",
        "ranges": [
            {"low": (100, 50, 50), "high": (130, 255, 255)},
        ],
        "draw_color": (255, 0, 0),  # BGR Blue
    },
    4: {  # YELLOW
        "name": "YELLOW",
        "ranges": [
            {"low": (20, 50, 50), "high": (35, 255, 255)},
        ],
        "draw_color": (0, 255, 255),  # BGR Yellow
    },
}

# 形状检测阈值
CONTOUR_AREA_MIN   = 200    # 最小轮廓面积（过滤小噪点）
CONTOUR_AREA_MAX   = 80000  # 最大轮廓面积（过滤背景干扰）
MAX_CONTOURS       = 30     # 每颜色最多处理轮廓数
CIRCULARITY_MIN    = 0.75   # 圆度阈值（越接近 1 越圆）
SQUARE_ASPECT_TOL  = 0.25   # 正方形长宽比容差（|w/h - 1| < 0.25）


# =============================================================================
# 辅助函数
# =============================================================================

def filter_objects(objects, image_w, image_h):
    """
    后处理过滤：面积/长宽比/置信度排序/Top-N 裁剪
    与原始赛题一逻辑完全一致，所有 task 共用。
    """
    max_area = image_w * image_h * MAX_AREA_RATIO
    kept = []

    for obj in objects:
        if obj.w <= 0 or obj.h <= 0:
            continue
        area = obj.w * obj.h
        if area > max_area:
            continue
        aspect = obj.w / obj.h
        if aspect > MAX_ASPECT_RATIO or aspect < 1.0 / MAX_ASPECT_RATIO:
            continue
        kept.append(obj)

    kept.sort(key=lambda item: item.score, reverse=True)
    return kept[:MAX_OBJECTS]


def map_coord(pixel_val, dim_size):
    """
    将画面坐标按比例映射到 0~255 区间。
    dim_size = 画面宽度或高度。
    """
    if dim_size <= 0:
        return 0
    mapped = int((pixel_val / dim_size) * 255)
    if mapped < 0:
        mapped = 0
    elif mapped > 255:
        mapped = 255
    return mapped


# =============================================================================
# EDC_Vision_System — 完整视觉任务框架
# =============================================================================

class EDC_Vision_System:
    """
    封装：
      - 摄像头采集
      - AI 模型推理（模型在构造时加载）
      - 非阻塞串口收/发
      - 赛题一~六状态机路由
    """

    def __init__(self):
        # --- 硬件句柄 ---
        self.cam = None
        self.ser = None
        self.serial_enabled = False

        # --- AI 模型 ---
        self.detector = None       # 13类 YOLO11 目标检测 (赛题一~四)
        self.head_detector = None  # 动物头部识别 YOLO11 (赛题五)

        # --- 状态机 ---
        self.current_task = 0      # 默认空闲，等待 STM32 发送任务切换指令
        self._rx_buffer   = bytearray()  # 串口接收滑动窗口缓存
        self._rx_dbg_cnt  = 0            # 调试打印计数器
        self.last_send_ticks = 0

        # --- 赛题三 稳定检测 ---
        self._t3_last_result = None      # 上一帧的识别结果
        self._t3_stable_cnt  = 0         # 连续相同帧计数

        # --- 统计 ---
        self.frame_id = 0


    # ==================================================================
    # 初始化阶段（循环外执行一次）
    # ==================================================================

    def init_models(self):
        """加载所有 AI 模型（耗时操作，启动时执行一次）"""
        print("[EDC] loading model:", MODEL_PATH)
        self.detector = nn.YOLO11(model=MODEL_PATH, dual_buff=True)

        model_w = self.detector.input_width()
        model_h = self.detector.input_height()
        print("[EDC] model input: {}x{}".format(model_w, model_h))

        if model_w != INPUT_WIDTH or model_h != INPUT_HEIGHT:
            raise RuntimeError(
                "Model input {}x{} != expected {}x{}".format(
                    model_w, model_h, INPUT_WIDTH, INPUT_HEIGHT
                )
            )
        print("[EDC] detector model loaded OK")

        # ---- 赛题五：动物头部识别模型 ----
        print("[EDC] loading head model:", HEAD_MODEL_PATH)
        self.head_detector = nn.YOLO11(model=HEAD_MODEL_PATH, dual_buff=True)

        head_w = self.head_detector.input_width()
        head_h = self.head_detector.input_height()
        print("[EDC] head model input: {}x{}".format(head_w, head_h))

        if head_w != HEAD_INPUT_WIDTH or head_h != HEAD_INPUT_HEIGHT:
            raise RuntimeError(
                "Head model input {}x{} != expected {}x{}".format(
                    head_w, head_h, HEAD_INPUT_WIDTH, HEAD_INPUT_HEIGHT
                )
            )
        print("[EDC] head detector model loaded OK")


    def init_camera(self):
        """打开摄像头"""
        print("[EDC] opening camera {}x{} @ {}fps".format(
            INPUT_WIDTH, INPUT_HEIGHT, CAMERA_FPS
        ))
        self.cam = camera.Camera(
            INPUT_WIDTH, INPUT_HEIGHT,
            self.detector.input_format(), fps=CAMERA_FPS
        )
        print("[EDC] camera opened")


    def init_serial(self):
        """打开串口 /dev/ttyS0, 配置为非阻塞读"""
        try:
            self.ser = serial.Serial(
                SERIAL_PORT, SERIAL_BAUD,
                timeout=SERIAL_TIMEOUT,
                rtscts=False, dsrdtr=False, xonxoff=False,
            )
            self.serial_enabled = True
            print("[EDC] Serial {} opened @ {}bps".format(SERIAL_PORT, SERIAL_BAUD))
        except Exception as e:
            self.ser = None
            self.serial_enabled = False
            print("[EDC] Serial init failed:", e)


    # ==================================================================
    # 串口协议 — 发送 10 字节结果帧
    # ==================================================================

    def send_result_frame(self, p0=0, p1=0, p2=0, p3=0, p4=0,
                           p5=0, p6=0, p7=0, p8=0, p9=0, p10=0):
        """
        发送 16 字节定长结果帧到 STM32（v2 升级版）。

        帧格式：
          [0] 0x55  [1] 0xAA  [2] CMD  [3..13] p0..p10  [14] CRC  [15] 0x0A
          CRC = (cmd + p0 + ... + p10) & 0xFF

        向后兼容：task_1/2 返回 5 元组，run() 自动补零到 11 个 payload。
        """
        if not self.serial_enabled or self.ser is None:
            return False

        cmd = self.current_task & 0xFF
        crc = (cmd + p0 + p1 + p2 + p3 + p4 + p5 + p6 + p7 + p8 + p9 + p10) & 0xFF

        frame = struct.pack(
            "<BBBBBBBBBBBBBBBB",
            0x55, 0xAA, cmd,
            p0, p1, p2, p3, p4, p5, p6, p7, p8, p9, p10,
            crc, 0x0A
        )

        try:
            self.ser.write(frame)
            self.ser.flush()
            return True
        except Exception as e:
            print("[EDC] send error:", e)
            return False


    # ==================================================================
    # 串口协议 — 非阻塞接收 STM32 任务切换指令
    # ==================================================================

    def recv_stm32_command(self):
        """
        滑动窗口缓存法 — 解析 STM32 发来的任务切换帧。
        含调试打印：每 30 次数据到达打印一次缓冲区状态，帧捕获时打印详情。
        """
        if not self.serial_enabled or self.ser is None:
            return None

        # ---- ① 持久化接收缓存（首次调用自动初始化） ----
        if not hasattr(self, '_rx_buffer'):
            self._rx_buffer = bytearray()
            self._rx_dbg_cnt = 0      # 调试打印计数器

        # ---- ② 块读取：一次性消费所有可用字节 ----
        try:
            n = self.ser.in_waiting
            if n > 0:
                chunk = self.ser.read(n)
                if chunk:
                    self._rx_buffer.extend(chunk)
                    # 调试：每次收到数据都打印原始十六进制
                    # hex_str = " ".join("{:02X}".format(b) for b in chunk)
                    # print("[RAW] +{}B buf={} : {}".format(
                    #    len(chunk), len(self._rx_buffer), hex_str))
        except serial.SerialException as e:
            print("[RX WARN] SerialException:", e)
            return None
        except Exception as e:
            print("[RX WARN] Unknown:", e)
            return None

        # ---- ③ 滑动窗口解析 ----
        last_cmd = None
        max_loops = 16          # 可靠链路，少量循环即可

        while len(self._rx_buffer) >= 10 and max_loops > 0:
            max_loops -= 1

            if self._rx_buffer[0] == 0x55 and self._rx_buffer[1] == 0xAA:

                crc_calc = (self._rx_buffer[2] + self._rx_buffer[3] +
                            self._rx_buffer[4] + self._rx_buffer[5] +
                            self._rx_buffer[6] + self._rx_buffer[7]) & 0xFF

                if (self._rx_buffer[8] == crc_calc and
                    self._rx_buffer[9] == 0x0A):

                    cmd = self._rx_buffer[2]
                    header_hex = " ".join("{:02X}".format(b)
                                          for b in self._rx_buffer[:10])
                    print("[RX OK] cmd={}, raw: {}".format(cmd, header_hex))

                    if 1 <= cmd <= 8:
                        last_cmd = cmd
                    elif cmd == 0xDD:
                        self._reset_mask_pending = True
                        print("[RX] Mask reset command received from STM32")

                    del self._rx_buffer[:10]
                else:
                    # CRC 或帧尾错误 → 打印前 10 字节用于诊断
                    bad_hex = " ".join("{:02X}".format(b)
                                       for b in self._rx_buffer[:10])
                    print("[RX FAIL] crc_calc={:02X}, raw: {}".format(
                        crc_calc, bad_hex))
                    del self._rx_buffer[0]
            else:
                # 头部不对 → 打印首字节（第一次出现时）
                if not hasattr(self, '_rx_head_mismatch_printed'):
                    self._rx_head_mismatch_printed = True
                    print("[RX WARN] head mismatch: buf[0]={:02X}, len={}".format(
                        self._rx_buffer[0], len(self._rx_buffer)))
                del self._rx_buffer[0]

        # ---- ④ 防爆缓存 ----
        if len(self._rx_buffer) > 120:
            print("[RX WARN] buffer overflow, clearing (len={})".format(
                len(self._rx_buffer)))
            self._rx_buffer = bytearray()

        return last_cmd


    # ==================================================================
    # 赛题处理函数 (task_0 ~ task_6)
    #
    # 每个 task 返回： (digit, color, shape, x, y)
    #   无结果时返回 (0, 0, 0, 0, 0)
    # ==================================================================

    def task_0(self, img):
        """
        空闲状态：不执行任何操作，等待 STM32 发送任务切换指令。
        仅在画面底部显示 "Idle" 提示。
        """
        img.draw_string(4, INPUT_HEIGHT - 16,
                        "Idle — waiting for STM32 cmd",
                        color=image.COLOR_GRAY)
        return (0, 0, 0, 0, 0)

    def task_1(self, img):
        """
        赛题一：数字识别 (AI)
        调用 13 类 YOLO 模型，取出 class_id >= 5 的数字目标。
        """
        objects = self.detector.detect(img, conf_th=CONF_TH, iou_th=IOU_TH)
        objects = filter_objects(objects, INPUT_WIDTH, INPUT_HEIGHT)

        if not objects:
            return (0, 0, 0, 0, 0)

        top = objects[0]

        # 仅识别数字（class_id: 5=digit_1, ..., 12=digit_8）
        if top.class_id >= DIGIT_CLASS_START:
            digit = top.class_id - 4             # 映射: 5→1, 12→8
            # 画框 + 标签
            img.draw_rect(top.x, top.y, top.w, top.h,
                          color=image.COLOR_GREEN, thickness=2)
            label = "{} {:.0f}%".format(
                CLASS_NAMES[top.class_id], top.score * 100
            )
            y_text = top.y - 14 if top.y >= 14 else top.y
            img.draw_string(top.x, y_text, label, color=image.COLOR_RED)

            return (digit, 0, 0, 0, 0)

        # 检测到动物但非数字 → 画框但不发送数字
        for obj in objects:
            img.draw_rect(obj.x, obj.y, obj.w, obj.h,
                          color=image.COLOR_YELLOW, thickness=1)

        return (0, 0, 0, 0, 0)


    def _img_to_opencv(self, maix_img):
        """
        MaixPy image → OpenCV BGR numpy 数组转换 (多级回退抗毁版)
        """
        h, w = INPUT_HEIGHT, INPUT_WIDTH

        # ---- 方案1: 现代 MaixPy 原生转 Numpy (最快) ----
        try:
            if hasattr(maix_img, 'to_numpy'):
                arr = maix_img.to_numpy()
                if len(arr.shape) == 3 and arr.shape[2] == 3:
                    return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
                return arr
        except Exception as e:
            print("[EDC diag] to_numpy() failed:", e)

        # ---- 方案2: 尝试获取字节流并硬解析 ----
        try:
            raw = None
            if hasattr(maix_img, 'to_bytes'):
                raw = maix_img.to_bytes()
            elif hasattr(maix_img, 'tobytes'):
                raw = maix_img.tobytes()
            else:
                raw = bytes(maix_img)   # 尝试内置强制转换

            if raw is not None:
                if len(raw) == w * h * 2:
                    # RGB565 -> BGR888
                    arr = np.frombuffer(raw, dtype=np.uint16).reshape(h, w)
                    r = ((arr >> 11) & 0x1F).astype(np.uint8) * 255 // 31
                    g = ((arr >> 5)  & 0x3F).astype(np.uint8) * 255 // 63
                    b = ((arr >> 0)  & 0x1F).astype(np.uint8) * 255 // 31
                    return cv2.merge([b, g, r])
                elif len(raw) == w * h * 3:
                    # RGB888 -> BGR888
                    arr = np.frombuffer(raw, dtype=np.uint8).reshape(h, w, 3)
                    return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
                else:
                    print("[EDC diag] Size mismatch: len={}, expected {} or {}. "
                          "Format may be YUV/JPEG.".format(
                          len(raw), w*h*2, w*h*3))
        except Exception as e:
            print("[EDC diag] bytes fallback failed:", e)

        # ---- 降级: 记录彻底失败并返回黑屏 ----
        print("[EDC ERROR] All image conversion methods failed! Returning black.")
        return np.zeros((h, w, 3), dtype=np.uint8)


    def _classify_shape(self, contour):
        """
        高级形状分类器：结合圆度、顶点数、长宽比与最小外接矩形占空比 (Extent)
        """
        area = cv2.contourArea(contour)
        peri = cv2.arcLength(contour, True)

        if area < CONTOUR_AREA_MIN or peri < 1:
            return (0, 0, 0)

        # 质心计算
        M = cv2.moments(contour)
        if M["m00"] < 1:
            return (0, 0, 0)
        cx = int(M["m10"] / M["m00"])
        cy = int(M["m01"] / M["m00"])

        # ----------------------------------------------------
        # 1. 优先判断圆形 (利用圆度公式)
        # ----------------------------------------------------
        circularity = (4.0 * math.pi * area) / (peri * peri)
        # 放宽圆度要求到 0.72，应对摄像头畸变和道具反光
        if circularity >= 0.72:
            # 增加二次校验：圆形的逼近顶点数不可能太少
            approx_c = cv2.approxPolyDP(contour, 0.04 * peri, True)
            if len(approx_c) >= 5:
                return (1, cx, cy)

        # ----------------------------------------------------
        # 2. 引入极强的几何特征：最小外接矩形占空比 (Extent)
        # 正方形占空比接近 1.0 (通常 0.85~1.0)
        # 三角形占空比接近 0.5 (通常 0.4~0.65)
        # ----------------------------------------------------
        rect = cv2.minAreaRect(contour)
        box_w, box_h = rect[1]
        box_area = box_w * box_h
        if box_area < 1:
            return (0, cx, cy)

        extent = area / box_area

        # 多边形逼近 (将 epsilon 从 0.02 放宽到 0.035，强制抹平因反光造成的钝角噪点)
        epsilon = 0.035 * peri
        approx = cv2.approxPolyDP(contour, epsilon, True)
        vertices = len(approx)

        # ----------------------------------------------------
        # 3. 三角形判断 (结合顶点数和占空比)
        # ----------------------------------------------------
        # 条件A：完美的 3 顶点
        # 条件B：被磨损成 4~5 顶点，但占空比 < 0.7 (物理上绝不可能是方形)
        if vertices == 3 or (3 <= vertices <= 5 and 0.35 <= extent <= 0.70):
            return (2, cx, cy)

        # ----------------------------------------------------
        # 4. 正方形判断 (结合顶点数、占空比、长宽比)
        # ----------------------------------------------------
        # 必须具备较高的占空比(>0.75) 且长宽比接近 1
        if 4 <= vertices <= 6 and extent > 0.75:
            _, _, w_rect, h_rect = cv2.boundingRect(approx)
            aspect_ratio = float(w_rect) / max(h_rect, 1)
            if abs(aspect_ratio - 1.0) < SQUARE_ASPECT_TOL:
                return (3, cx, cy)

        return (0, cx, cy)


    def task_2(self, img):
        """
        赛题二：传统视觉 — HSV 颜色 + 几何形状识别 (OpenCV 实现)

        流程：
          1. MaixPy image → OpenCV BGR numpy
          2. BGR → HSV 色彩空间
          3. 对红/绿/蓝/黄逐色生成掩膜 → 形态学开运算去噪
          4. 查找轮廓 → 面积过滤 → 多边形逼近分类形状
          5. 将结果通过 send_result_frame 发出

        输出帧字段:
          digit=0, color=颜色ID, shape=形状ID, x/y=映射坐标
        """
        # ---- ① 图像格式转换 (MaixPy → OpenCV) ----
        frame = self._img_to_opencv(img)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # 结果变量
        best_color = 0
        best_shape = 0
        best_score = 0       # 综合得分 = 面积
        best_cx, best_cy = 0, 0

        # ---- ② 遍历四种颜色 ----
        for color_id, cfg in COLOR_RANGES.items():
            # 合并该颜色的所有 HSV 区间（红色有两个区间）
            mask = None
            for r in cfg["ranges"]:
                low  = np.array(r["low"],  dtype=np.uint8)
                high = np.array(r["high"], dtype=np.uint8)
                m = cv2.inRange(hsv, low, high)
                mask = m if mask is None else cv2.bitwise_or(mask, m)

            # ---- ③ 形态学开运算去噪 ----
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)

            # ---- ④ 查找轮廓 ----
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )
            # 按面积降序，限制处理数
            contours = sorted(contours, key=cv2.contourArea, reverse=True)
            contours = contours[:MAX_CONTOURS]

            # ---- ⑤ 遍历有效轮廓 ----
            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area < CONTOUR_AREA_MIN or area > CONTOUR_AREA_MAX:
                    continue

                shape_id, cx, cy = self._classify_shape(cnt)
                if shape_id == 0:
                    continue

                # 每个颜色只取面积最大的可分类目标
                if area > best_score:
                    best_score = area
                    best_color = color_id
                    best_shape = shape_id
                    best_cx, best_cy = cx, cy

                break   # 找到就跳出，不处理同颜色更小的轮廓

        # ---- ⑥ 可视化：在 OpenCV 画面上标注结果 ----
        if best_color > 0 and best_shape > 0:
            draw_color = COLOR_RANGES[best_color]["draw_color"]
            shape_names = {1: "Circle", 2: "Triangle", 3: "Square"}
            color_name  = COLOR_RANGES[best_color]["name"]

            cv2.circle(frame, (best_cx, best_cy), 5, draw_color, -1)
            cv2.putText(frame,
                        "{} {}".format(color_name,
                                       shape_names.get(best_shape, "")),
                        (best_cx + 10, best_cy - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, draw_color, 2)

            print("[EDC] task_2: color={}, shape={}, pos=({},{})".format(
                color_name, shape_names.get(best_shape, "?"),
                best_cx, best_cy
            ))

        # ---- ⑦ 将 OpenCV 标注画面写回 MaixPy image（用于 MaixVision 显示） ----
        # 此步为逐像素操作，开销较大。若不需要显示 OpenCV 标注画面可跳过。
        try:
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            h, w, _ = rgb.shape
            for y in range(h):
                for x in range(w):
                    r, g, b = (int(rgb[y, x, 0]),
                               int(rgb[y, x, 1]),
                               int(rgb[y, x, 2]))
                    img.set_pixel(x, y, image.Color.from_rgb(r, g, b))
        except Exception:
            pass   # 写回失败不影响功能，保留原始画面

        # ---- ⑧ 返回结果（digit 固定为 0，赛题二不识别数字） ----
        return (0, best_color, best_shape,
                map_coord(best_cx, INPUT_WIDTH),
                map_coord(best_cy, INPUT_HEIGHT))


    def task_3(self, img):
        """
        赛题三：多数字 + 多图形识别（AI + OpenCV 双通道）

        11 字节载荷编码（半字节压缩）：
          p0  = is_stable
          p1  = (d[0]<<4) | d[1]      数字 1~2
          p2  = (d[2]<<4) | d[3]      数字 3~4
          p3  = (d[4]<<4) | d[5]      数字 5~6
          p4  = tri_cnt                三角形数量
          p5  = sq_cnt                 正方形数量
          p6  = cir_cnt                圆形数量
          p7  = (sc[0]<<4) | sc[1]    形状颜色 1~2
          p8  = (sc[2]<<4) | sc[3]    形状颜色 3~4
          p9  = (sc[4]<<4) | sc[5]    形状颜色 5~6
          p10 = 0 (reserved)
        """
        # ---- ① AI 数字识别 ----
        objects = self.detector.detect(img, conf_th=CONF_TH, iou_th=IOU_TH)
        objects = filter_objects(objects, INPUT_WIDTH, INPUT_HEIGHT)

        digits_vals = []
        for obj in objects:
            if obj.class_id >= DIGIT_CLASS_START:
                val = obj.class_id - 4              # 5→1 ... 12→8
                if 1 <= val <= 8:
                    digits_vals.append(val)
                    img.draw_rect(obj.x, obj.y, obj.w, obj.h,
                                  color=image.COLOR_GREEN, thickness=2)
        digits_vals.sort()

        # ---- ② OpenCV 图形识别 ----
        frame = self._img_to_opencv(img)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        tri_colors = []    # 三角形对应的颜色 ID
        sq_colors  = []    # 正方形对应的颜色 ID
        cir_colors = []    # 圆形对应的颜色 ID

        for color_id, cfg in COLOR_RANGES.items():
            mask = None
            for r in cfg["ranges"]:
                low  = np.array(r["low"],  dtype=np.uint8)
                high = np.array(r["high"], dtype=np.uint8)
                m = cv2.inRange(hsv, low, high)
                mask = m if mask is None else cv2.bitwise_or(mask, m)

            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)

            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            contours = sorted(contours, key=cv2.contourArea, reverse=True)
            contours = contours[:MAX_CONTOURS]

            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area < CONTOUR_AREA_MIN or area > CONTOUR_AREA_MAX:
                    continue
                shape_id, _, _ = self._classify_shape(cnt)
                if shape_id == 0:
                    continue
                # 按形状分类收集颜色 ID
                if shape_id == 1:    cir_colors.append(color_id)
                elif shape_id == 2:  tri_colors.append(color_id)
                elif shape_id == 3:  sq_colors.append(color_id)
                # 允许同一种颜色下识别出多个不同的合法图形（红三角 + 红方块等）

        # ---- ③ 数据整理 ----
        tri_cnt = len(tri_colors)
        sq_cnt  = len(sq_colors)
        cir_cnt = len(cir_colors)

        # 数字补齐到 6 个
        digits_vals = (digits_vals + [0] * 6)[:6]
        # 形状颜色拼接并补齐到 6 个
        shape_colors = (tri_colors + sq_colors + cir_colors + [0] * 6)[:6]

        # ---- ④ 稳定判定（连续 15 帧相同才锁定） ----
        cur_result = (tuple(digits_vals), tuple(shape_colors),
                      tri_cnt, sq_cnt, cir_cnt)
        is_stable = 0

        if any(digits_vals) or tri_cnt > 0 or sq_cnt > 0 or cir_cnt > 0:
            if cur_result == self._t3_last_result:
                self._t3_stable_cnt += 1
                if self._t3_stable_cnt >= 5:          # 5帧(~0.5s)即可锁定
                    is_stable = 1
            else:
                self._t3_last_result = cur_result
                self._t3_stable_cnt = 0
        else:
            self._t3_last_result = None
            self._t3_stable_cnt  = 0

        # ---- ⑤ 调试打印 + LCD 显示 ----
        status = "LOCK" if is_stable else "scan"
        active_digits = [d for d in digits_vals if d]
        print("[T3] {} | digits={} | tri={} col={} | sq={} col={} | cir={} col={}".format(
              status, active_digits,
              tri_cnt, tri_colors, sq_cnt, sq_colors, cir_cnt, cir_colors))

        img.draw_string(4, INPUT_HEIGHT - 32,
                        "T3:{} d{} t{} s{} c{}".format(
                        status, len(active_digits),
                        tri_cnt, sq_cnt, cir_cnt),
                        color=image.COLOR_GREEN if is_stable else image.COLOR_YELLOW)

        # ---- ⑥ 半字节合并打包（11 字节 payload） ----
        p0 = is_stable
        p1 = (digits_vals[0] << 4) | digits_vals[1]
        p2 = (digits_vals[2] << 4) | digits_vals[3]
        p3 = (digits_vals[4] << 4) | digits_vals[5]
        p4 = tri_cnt
        p5 = sq_cnt
        p6 = cir_cnt
        p7  = (shape_colors[0] << 4) | shape_colors[1]
        p8  = (shape_colors[2] << 4) | shape_colors[3]
        p9  = (shape_colors[4] << 4) | shape_colors[5]
        p10 = 0

        return (p0, p1, p2, p3, p4, p5, p6, p7, p8, p9, p10)


    def task_4(self, img):
        """
        赛题四：动物+激光追踪 — 双目标视觉伺服

        返回 11 字节 payload:
          p0 = 追踪状态 (0=都没找到, 1=仅动物, 2=两者都找到)
          p1,p2 = 动物中心 X,Y (0~255)
          p3,p4 = 激光中心 X,Y (0~255)
          p5~p10 = 0
        """
        # 【核心修复】在任何画图操作之前，先拷贝一张纯净的底片给 OpenCV！
        try:
            clean_frame = self._img_to_opencv(img)
        except Exception as e:
            print("[T4] cvt error:", e)
            return (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)

        # ---- ① AI 动物检测 ----
        objects = self.detector.detect(img, conf_th=CONF_TH, iou_th=IOU_TH)
        objects = filter_objects(objects, INPUT_WIDTH, INPUT_HEIGHT)

        # ---- 静态掩膜与追踪状态初始化 (带任务切换自动重置) ----
        if getattr(self, '_t4_last_task', -1) != self.current_task or getattr(self, '_need_reset', False):
            self._t4_last_task = self.current_task
            self._need_reset = False
            self._t4_board_cx = -1        # -1 表示还未锁定物理白板中心
            self._t4_board_cy = -1
            self._t4_last_lx = INPUT_WIDTH // 2
            self._t4_last_ly = INPUT_HEIGHT // 2
            self._t4_lost_cnt = 999       # 初始全图搜索模式
            self._t4_max_jump = 50        # 波门半径 (像素)
            self._t4_max_lost = 5         # 连续丢失容忍帧数
            print("[T4] Task entered, waiting to lock board center...")

        best_animal  = None
        animal_cx = animal_cy = 0

        for obj in objects:
            if obj.class_id <= ANIMAL_CLASS_END:
                if best_animal is None or obj.score > best_animal.score:
                    best_animal = obj
                img.draw_rect(obj.x, obj.y, obj.w, obj.h,
                              color=image.COLOR_GREEN, thickness=2)
            elif obj.class_id >= DIGIT_CLASS_START:
                img.draw_rect(obj.x, obj.y, obj.w, obj.h,
                              color=image.COLOR_YELLOW, thickness=1)

        if best_animal is not None:
            animal_cx = best_animal.x + best_animal.w // 2
            animal_cy = best_animal.y + best_animal.h // 2
            img.draw_cross(animal_cx, animal_cy,
                           color=image.COLOR_GREEN, size=10, thickness=2)

        # ---- ② OpenCV 激光斑检测（R-G 通道相减法 + 静态白板掩膜） ----
        laser_cx = laser_cy = 0
        has_laser = False

        try:
            # 【核心修复】双通道互补：R-G 相减法(抗白底) + R 单通道高阈值(保召回)
            r_channel = clean_frame[:, :, 2]
            g_channel = clean_frame[:, :, 1]

            # 策略A: 高反差红晕 (免疫老虎橘黄色)
            # 老虎橘黄 R-G≈80~100，真激光边缘 R-G 逼近 200，阈值拉到 120 彻底隔离
            red_diff = cv2.subtract(r_channel, g_channel)
            _, diff_mask = cv2.threshold(red_diff, 120, 255, cv2.THRESH_BINARY)

            # 策略B: 极度曝光白芯 (召回过曝激光中心)
            # 废弃危险的 R>220 单通道，改用灰度图：激光过曝中心纯白(RGB全255)，老虎不可能纯白
            gray = cv2.cvtColor(clean_frame, cv2.COLOR_BGR2GRAY)
            _, white_mask = cv2.threshold(gray, 245, 255, cv2.THRESH_BINARY)

            # 双策略 OR：红晕 或 白芯 → 候选光斑
            bright_mask = cv2.bitwise_or(diff_mask, white_mask)

            # --- 静态 ROI 掩膜：锁定标定板物理区域 ---
            if self._t4_board_cx != -1:
                roi_mask = np.zeros(bright_mask.shape, dtype=np.uint8)
                roi_w = 300
                roi_h = 380
                x1 = max(0, self._t4_board_cx - roi_w // 2)
                y1 = max(0, self._t4_board_cy - roi_h // 2)
                x2 = min(clean_frame.shape[1], self._t4_board_cx + roi_w // 2)
                y2 = min(clean_frame.shape[0], self._t4_board_cy + roi_h // 2)
                cv2.rectangle(roi_mask, (x1, y1), (x2, y2), 255, -1)
                # 【新增可视化】在屏幕画面上绘制蓝色 ROI 边框，用于现场调试
                img.draw_rect(x1, y1, x2 - x1, y2 - y1, color=image.COLOR_BLUE, thickness=2)
                img.draw_string(x1, max(0, y1 - 15), "STATIC ROI", color=image.COLOR_BLUE)
                bright_mask = cv2.bitwise_and(bright_mask, bright_mask, mask=roi_mask)
            # 还没锁定白板中心，全图不加掩膜，等待捕获第一帧复位激光

            contours, _ = cv2.findContours(
                bright_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if contours:
                # 提取所有合格候选点 (面积 0~150)
                candidates = []
                for c in contours:
                    area = cv2.contourArea(c)
                    if 0 <= area <= 150:
                        M = cv2.moments(c)
                        if M["m00"] > 0:
                            cx = int(M["m10"] / M["m00"])
                            cy = int(M["m01"] / M["m00"])
                        else:
                            x, y, w, h = cv2.boundingRect(c)
                            cx = x + w // 2
                            cy = y + h // 2
                        candidates.append((area, cx, cy))

                if candidates:
                    # 全图面积最大的候选点 (用于夺权判定)
                    largest_cand = max(candidates, key=lambda v: v[0])

                    # 【静态标定逻辑】进入任务后第一次抓到高亮斑，强制认作物理白板中心
                    if self._t4_board_cx == -1:
                        self._t4_board_cx = largest_cand[1]
                        self._t4_board_cy = largest_cand[2]
                        laser_cx = largest_cand[1]
                        laser_cy = largest_cand[2]
                        has_laser = True
                        print("[T4] Board Static Center LOCKED at ({}, {})".format(laser_cx, laser_cy))

                    elif self._t4_lost_cnt < self._t4_max_lost:
                        # 【追踪模式】找波门内距上一帧最近的候选点
                        closest_dist = 999999
                        best_cx = best_cy = 0
                        best_area = 0
                        for area, cx, cy in candidates:
                            dist_sq = (cx - self._t4_last_lx)**2 + \
                                      (cy - self._t4_last_ly)**2
                            if dist_sq < (self._t4_max_jump ** 2) and \
                               dist_sq < closest_dist:
                                closest_dist = dist_sq
                                best_cx, best_cy, best_area = cx, cy, area
                        if closest_dist != 999999:
                            # 【绝对体量夺权】全图最大光斑 > 波门内 1.5 倍 且 > 8px → 强制易主
                            if largest_cand[0] > (best_area * 1.5) and \
                               largest_cand[0] > 8:
                                laser_cx = largest_cand[1]
                                laser_cy = largest_cand[2]
                            else:
                                laser_cx = best_cx
                                laser_cy = best_cy
                            has_laser = True
                        # 波门内无匹配: has_laser=False, lost_cnt 自然累加
                    else:
                        # 【搜索模式】丢失太久，无视距离，取全图面积最大点
                        laser_cx = largest_cand[1]
                        laser_cy = largest_cand[2]
                        has_laser = True

            # EMA 平滑 + 状态更新
            if has_laser:
                if self._t4_lost_cnt < self._t4_max_lost:
                    laser_cx = int(0.6 * laser_cx + 0.4 * self._t4_last_lx)
                    laser_cy = int(0.6 * laser_cy + 0.4 * self._t4_last_ly)
                self._t4_last_lx = laser_cx
                self._t4_last_ly = laser_cy
                self._t4_lost_cnt = 0
            else:
                self._t4_lost_cnt += 1

        except Exception as e:
            print("[T4] laser detect error:", e)
            self._t4_lost_cnt += 1

        # 在 MaixPy 图像上绘制激光光斑标注（直观显示识别结果）
        if has_laser:
            img.draw_circle(laser_cx, laser_cy, 12,
                            color=image.COLOR_RED, thickness=2)
            img.draw_circle(laser_cx, laser_cy, 2,
                            color=image.COLOR_RED, thickness=-1)

        # ---- ③ 状态打包 ----
        # 【掩膜未生成时强制 p0=0，禁止 STM32 运动】
        if self._t4_board_cx == -1 and not has_laser:
            p0 = 0  # 掩膜尚未就绪且无激光 → 告诉 STM32 原地等待
        elif best_animal is not None and has_laser:
            p0 = 2
        elif best_animal is not None:
            p0 = 1
        else:
            p0 = 0

        p1 = map_coord(animal_cx, INPUT_WIDTH)
        p2 = map_coord(animal_cy, INPUT_HEIGHT)
        p3 = map_coord(laser_cx, INPUT_WIDTH)
        p4 = map_coord(laser_cy, INPUT_HEIGHT)

        # ---- ④ 调试打印 ----
        print("[T4] state={} | animal=({},{}) mapped=({},{}) | laser=({},{}) mapped=({},{})".format(
              p0, animal_cx, animal_cy, p1, p2,
              laser_cx, laser_cy, p3, p4))

        img.draw_string(4, INPUT_HEIGHT - 16,
                        "T4:st{} A({},{}) L({},{})".format(
                        p0, p1, p2, p3, p4),
                        color=image.COLOR_GREEN if p0 >= 2 else image.COLOR_YELLOW)

        return (p0, p1, p2, p3, p4, 0, 0, 0, 0, 0, 0)


    def task_5(self, img):
        """
        赛题五：多目标快速追踪 — 贪心最近目标 + 30帧锁定击杀

        返回 11 字节 payload:
          p0 = 追踪状态 (0=都没找到, 1=仅有动物, 2=激光命中目标)
          p1,p2 = 最佳动物中心 X,Y (0~255)
          p3,p4 = 激光中心 X,Y (0~255)
          p5    = 已击杀数量
          p6~p10 = 0
        """
        # 【核心修复】在任何画图操作之前，先拷贝一张纯净的底片给 OpenCV！
        try:
            clean_frame = self._img_to_opencv(img)
        except Exception as e:
            print("[T5] cvt error:", e)
            return (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)

        # ---- ① AI 头部检测 (赛题五专用模型) ----
        objects = self.head_detector.detect(img, conf_th=CONF_TH, iou_th=IOU_TH)
        objects = filter_objects(objects, INPUT_WIDTH, INPUT_HEIGHT)

        # ---- 任务切换自动重置 ----
        if getattr(self, '_t5_last_task', -1) != self.current_task or getattr(self, '_need_reset', False):
            self._t5_last_task = self.current_task
            self._need_reset = False
            self._t5_board_cx = -1
            self._t5_board_cy = -1
            self._t5_last_lx = INPUT_WIDTH // 2
            self._t5_last_ly = INPUT_HEIGHT // 2
            self._t5_lost_cnt = 999
            self._t5_max_jump = 50
            self._t5_max_lost = 5
            self._t5_visited_heads = []     # 已击杀目标黑名单
            self._t5_lock_frames = 0        # 锁定帧计数器
            self._t5_current_target = None  # 当前锁定的目标坐标 (cx, cy)
            self._t5_all_clear      = False # 全清标志 (击杀最后目标瞬间置位)
            self._t5_last_laser_cx = INPUT_WIDTH // 2   # 最后有效激光坐标 (用于锁定后防回拉)
            self._t5_last_laser_cy = INPUT_HEIGHT // 2
            print("[T5] Task entered, reset all multi-target states.")

        # ---- ② OpenCV 激光斑检测（R-G 通道相减法 + 静态白板掩膜） ----
        laser_cx = laser_cy = 0
        has_laser = False

        try:
            r_channel = clean_frame[:, :, 2]
            g_channel = clean_frame[:, :, 1]

            red_diff = cv2.subtract(r_channel, g_channel)
            _, diff_mask = cv2.threshold(red_diff, 120, 255, cv2.THRESH_BINARY)

            # 策略B: 极度曝光白芯 (召回过曝激光中心)
            gray = cv2.cvtColor(clean_frame, cv2.COLOR_BGR2GRAY)
            _, white_mask = cv2.threshold(gray, 245, 255, cv2.THRESH_BINARY)

            bright_mask = cv2.bitwise_or(diff_mask, white_mask)

            # --- 静态 ROI 掩膜：锁定标定板物理区域 ---
            if self._t5_board_cx != -1:
                roi_mask = np.zeros(bright_mask.shape, dtype=np.uint8)
                roi_w = 300
                roi_h = 380
                x1 = max(0, self._t5_board_cx - roi_w // 2)
                y1 = max(0, self._t5_board_cy - roi_h // 2)
                x2 = min(clean_frame.shape[1], self._t5_board_cx + roi_w // 2)
                y2 = min(clean_frame.shape[0], self._t5_board_cy + roi_h // 2)
                cv2.rectangle(roi_mask, (x1, y1), (x2, y2), 255, -1)
                img.draw_rect(x1, y1, x2 - x1, y2 - y1, color=image.COLOR_BLUE, thickness=2)
                img.draw_string(x1, max(0, y1 - 15), "STATIC ROI", color=image.COLOR_BLUE)
                bright_mask = cv2.bitwise_and(bright_mask, bright_mask, mask=roi_mask)

            contours, _ = cv2.findContours(
                bright_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if contours:
                candidates = []
                for c in contours:
                    area = cv2.contourArea(c)
                    if 0 <= area <= 150:
                        M = cv2.moments(c)
                        if M["m00"] > 0:
                            cx = int(M["m10"] / M["m00"])
                            cy = int(M["m01"] / M["m00"])
                        else:
                            x, y, w, h = cv2.boundingRect(c)
                            cx = x + w // 2
                            cy = y + h // 2
                        candidates.append((area, cx, cy))

                if candidates:
                    largest_cand = max(candidates, key=lambda v: v[0])

                    # 首次捕获 → 锁定白板中心
                    if self._t5_board_cx == -1:
                        self._t5_board_cx = largest_cand[1]
                        self._t5_board_cy = largest_cand[2]
                        laser_cx = largest_cand[1]
                        laser_cy = largest_cand[2]
                        has_laser = True
                        print("[T5] Board Static Center LOCKED at ({}, {})".format(laser_cx, laser_cy))

                    elif self._t5_lost_cnt < self._t5_max_lost:
                        closest_dist = 999999
                        best_cx = best_cy = 0
                        best_area = 0
                        for area, cx, cy in candidates:
                            dist_sq = (cx - self._t5_last_lx)**2 + \
                                      (cy - self._t5_last_ly)**2
                            if dist_sq < (self._t5_max_jump ** 2) and \
                               dist_sq < closest_dist:
                                closest_dist = dist_sq
                                best_cx, best_cy, best_area = cx, cy, area
                        if closest_dist != 999999:
                            if largest_cand[0] > (best_area * 1.5) and \
                               largest_cand[0] > 8:
                                laser_cx = largest_cand[1]
                                laser_cy = largest_cand[2]
                            else:
                                laser_cx = best_cx
                                laser_cy = best_cy
                            has_laser = True
                    else:
                        laser_cx = largest_cand[1]
                        laser_cy = largest_cand[2]
                        has_laser = True

            if has_laser:
                if self._t5_lost_cnt < self._t5_max_lost:
                    laser_cx = int(0.6 * laser_cx + 0.4 * self._t5_last_lx)
                    laser_cy = int(0.6 * laser_cy + 0.4 * self._t5_last_ly)
                self._t5_last_lx = laser_cx
                self._t5_last_ly = laser_cy
                self._t5_lost_cnt = 0
                # 记忆最后有效激光坐标（锁定后防回拉用）
                self._t5_last_laser_cx = laser_cx
                self._t5_last_laser_cy = laser_cy
            else:
                self._t5_lost_cnt += 1

        except Exception as e:
            print("[T5] laser detect error:", e)
            self._t5_lost_cnt += 1

        # 绘制激光光斑
        if has_laser:
            img.draw_circle(laser_cx, laser_cy, 12,
                            color=image.COLOR_RED, thickness=2)
            img.draw_circle(laser_cx, laser_cy, 2,
                            color=image.COLOR_RED, thickness=-1)

        # ---- ③ 目标仇恨锁定 + 贪心最近目标算法 ----
        best_animal_cx = best_animal_cy = 0
        target_valid = False

        # 【核心修复：有锁定则死咬，无视 YOLO 当前帧是否看到它】
        if self._t5_current_target is not None:
            best_animal_cx, best_animal_cy = self._t5_current_target
            target_valid = True
            # 蓝色准星标记锁定目标
            img.draw_cross(best_animal_cx, best_animal_cy,
                           color=image.COLOR_BLUE, size=20, thickness=3)
        else:
            # 无锁定时才执行贪心搜索
            valid_candidates = []
            for obj in objects:
                if obj.class_id <= ANIMAL_CLASS_END:
                    cx = obj.x + obj.w // 2
                    cy = obj.y + obj.h // 2

                    is_visited = False
                    for vx, vy in self._t5_visited_heads:
                        if math.hypot(cx - vx, cy - vy) < 30:
                            is_visited = True
                            break

                    if not is_visited:
                        dist = math.hypot(cx - self._t5_last_lx, cy - self._t5_last_ly)
                        valid_candidates.append((dist, cx, cy, obj))

            if valid_candidates:
                valid_candidates.sort(key=lambda x: x[0])
                _, best_animal_cx, best_animal_cy, best_obj = valid_candidates[0]
                # 【核心修复：一旦贪心选中，立刻锁定！】
                self._t5_current_target = (best_animal_cx, best_animal_cy)
                target_valid = True

        # 显示辅助：黄框=活目标，红叉=已击杀
        for obj in objects:
            if obj.class_id <= ANIMAL_CLASS_END:
                cx = obj.x + obj.w // 2
                cy = obj.y + obj.h // 2
                is_visited = any(math.hypot(cx - vx, cy - vy) < 30
                                 for vx, vy in self._t5_visited_heads)
                if is_visited:
                    img.draw_cross(cx, cy, color=image.COLOR_RED, size=15, thickness=2)
                else:
                    img.draw_rect(obj.x, obj.y, obj.w, obj.h,
                                  color=image.COLOR_YELLOW, thickness=1)

        # 激光→锁定目标的追踪线
        if target_valid:
            img.draw_line(self._t5_last_lx, self._t5_last_ly,
                          best_animal_cx, best_animal_cy,
                          color=image.COLOR_GREEN, thickness=2)

        # --- 击杀倒计时判定（释放锁定的唯一出口） ---
        if target_valid and has_laser:
            err_dist = math.hypot(best_animal_cx - laser_cx,
                                  best_animal_cy - laser_cy)
            if err_dist <= 10:
                self._t5_lock_frames += 1
                if self._t5_lock_frames >= 30:
                    self._t5_visited_heads.append((best_animal_cx, best_animal_cy))
                    # 【核心修复：击杀完成，释放锁定，让下一帧去找新目标】
                    self._t5_current_target = None
                    self._t5_lock_frames = 0

                    # 【加速全清检测】击杀瞬间立即扫描 objects，看是否还有活目标
                    remaining = 0
                    for obj in objects:
                        if obj.class_id <= ANIMAL_CLASS_END:
                            ox = obj.x + obj.w // 2
                            oy = obj.y + obj.h // 2
                            if not any(math.hypot(ox - vx, oy - vy) < 30
                                      for vx, vy in self._t5_visited_heads):
                                remaining += 1
                    if remaining == 0:
                        self._t5_all_clear = True

                    print("[T5] TARGET ELIMINATED! Lock released. Total kills: {}".format(
                        len(self._t5_visited_heads)))
            else:
                self._t5_lock_frames = 0

        # ---- ④ 状态打包 ----
        kills = len(self._t5_visited_heads)

        # 全清检测 (击杀瞬间已判定，此处直接消费)
        all_clear = 1 if getattr(self, '_t5_all_clear', False) else 0

        # 【掩膜未生成时强制 p0=0，禁止 STM32 运动】
        if self._t5_board_cx == -1 and not has_laser:
            p0 = 0  # 掩膜尚未就绪且无激光 → 告诉 STM32 原地等待
            p3 = map_coord(laser_cx, INPUT_WIDTH)
            p4 = map_coord(laser_cy, INPUT_HEIGHT)
        # 【防回拉】锁定目标后若激光短暂丢失，伪装成 p0=2 并用最后记忆的激光坐标，
        # 避免 STM32 误判激光飞出而触发惯性滑行 / 盲估拉回。
        elif self._t5_current_target is not None and not has_laser:
            p0 = 2  # 伪装激光仍在，禁止 STM32 回拉
            p3 = map_coord(self._t5_last_laser_cx, INPUT_WIDTH)
            p4 = map_coord(self._t5_last_laser_cy, INPUT_HEIGHT)
        else:
            p0 = 2 if (target_valid and has_laser) else (1 if target_valid else 0)
            p3 = map_coord(laser_cx, INPUT_WIDTH)
            p4 = map_coord(laser_cy, INPUT_HEIGHT)

        p1 = map_coord(best_animal_cx, INPUT_WIDTH)
        p2 = map_coord(best_animal_cy, INPUT_HEIGHT)

        print("[T5] state={} | target=({},{}) | laser=({},{}) | kills={} | lock_frames={}".format(
              p0, p1, p2, p3, p4, kills, self._t5_lock_frames))

        img.draw_string(4, INPUT_HEIGHT - 16,
                        "T5:st{} K:{} A({},{}) L({},{})".format(
                        p0, kills, p1, p2, p3, p4),
                        color=image.COLOR_GREEN if p0 >= 2 else image.COLOR_YELLOW)

        return (p0, p1, p2, p3, p4, kills, all_clear, 0, 0, 0, 0)


    # ==================================================================
    # 赛题六 — 辅助方法（原版 newmain.py bytearray 算法，100% 复现）
    # ==================================================================

    # --- 基础工具 ---

    @staticmethod
    def _t6_idx(x, y):
        return y * INPUT_WIDTH + x

    @staticmethod
    def _t6_in_img(x, y):
        return 0 <= x < INPUT_WIDTH and 0 <= y < INPUT_HEIGHT

    @staticmethod
    def _t6_dist2(x1, y1, x2, y2):
        dx = x1 - x2
        dy = y1 - y2
        return dx * dx + dy * dy

    @staticmethod
    def _t6_count_mask(mask):
        c = 0
        for v in mask:
            if v:
                c += 1
        return c

    @staticmethod
    def _t6_clamp(v, lo, hi):
        if v < lo: return lo
        if v > hi: return hi
        return v

    def _t6_is_safe(self, safe_white, x, y):
        if not self._t6_in_img(x, y):
            return False
        return safe_white[self._t6_idx(x, y)] == 1

    @staticmethod
    def _t6_percentile_value(values, percent):
        if not values:
            return 0
        values.sort()
        n = len(values)
        k = int(n * percent / 100)
        if k < 0: k = 0
        if k >= n: k = n - 1
        return values[k]

    # --- 自适应参数 ---

    def _t6_adaptive_safe_margin(self, R):
        if R < 75:
            return 1
        elif R < 105:
            return T6_SAFE_MARGIN_FAR
        elif R < 140:
            return T6_SAFE_MARGIN_MID
        else:
            return T6_SAFE_MARGIN_NEAR

    def _t6_adaptive_roi_shrink(self, R):
        s = int(R * 0.04)
        return self._t6_clamp(s, T6_ROI_SHRINK_MIN, T6_ROI_SHRINK_MAX)

    def _t6_adaptive_center_search_r(self, R):
        s = int(R * T6_CENTER_SEARCH_RATIO)
        return self._t6_clamp(s, T6_CENTER_SEARCH_MIN, T6_CENTER_SEARCH_MAX)

    # --- 黑色墙壁识别 ---

    def _t6_build_black_mask(self, gray_bytes):
        n = min(len(gray_bytes), INPUT_WIDTH * INPUT_HEIGHT)
        mask = bytearray(INPUT_WIDTH * INPUT_HEIGHT)
        for i in range(n):
            if gray_bytes[i] < T6_BLACK_TH:
                mask[i] = 1
        print("raw black pixels:", self._t6_count_mask(mask))
        return mask

    def _t6_clean_black_mask(self, mask):
        """去掉真正孤立的黑点"""
        out = bytearray(INPUT_WIDTH * INPUT_HEIGHT)
        for y in range(1, INPUT_HEIGHT - 1):
            for x in range(1, INPUT_WIDTH - 1):
                p = self._t6_idx(x, y)
                if mask[p] == 0:
                    continue
                cnt = 0
                for dx, dy in T6_DIR8:
                    if mask[self._t6_idx(x + dx, y + dy)]:
                        cnt += 1
                if cnt >= 1:
                    out[p] = 1
        print("clean black pixels:", self._t6_count_mask(out))
        return out

    def _t6_filter_black_components(self, mask):
        """连通域过滤：删除小噪声、贴边细长黑条"""
        visited = bytearray(INPUT_WIDTH * INPUT_HEIGHT)
        out = bytearray(INPUT_WIDTH * INPUT_HEIGHT)
        kept = 0
        drop_small = 0
        drop_skinny = 0
        kept_pixels = 0
        for y in range(INPUT_HEIGHT):
            for x in range(INPUT_WIDTH):
                p0 = self._t6_idx(x, y)
                if mask[p0] == 0 or visited[p0]:
                    continue
                q = [p0]
                visited[p0] = 1
                head = 0
                pixels = []
                minx, maxx = x, x
                miny, maxy = y, y
                while head < len(q):
                    cur = q[head]
                    head += 1
                    px = cur % INPUT_WIDTH
                    py = cur // INPUT_WIDTH
                    pixels.append(cur)
                    if px < minx: minx = px
                    if px > maxx: maxx = px
                    if py < miny: miny = py
                    if py > maxy: maxy = py
                    for dx, dy in T6_DIR4:
                        nx, ny = px + dx, py + dy
                        if not self._t6_in_img(nx, ny):
                            continue
                        ni = self._t6_idx(nx, ny)
                        if visited[ni] or mask[ni] == 0:
                            continue
                        visited[ni] = 1
                        q.append(ni)
                area = len(pixels)
                w = maxx - minx + 1
                h = maxy - miny + 1
                if area < T6_BLACK_COMPONENT_MIN_AREA:
                    drop_small += 1
                    continue
                touches_border = (
                    minx <= T6_BORDER_IGNORE or
                    miny <= T6_BORDER_IGNORE or
                    maxx >= INPUT_WIDTH - 1 - T6_BORDER_IGNORE or
                    maxy >= INPUT_HEIGHT - 1 - T6_BORDER_IGNORE
                )
                ratio = w / h if h > 0 else 99
                if ratio < 1.0:
                    ratio = 1.0 / ratio
                if touches_border and ratio > T6_SKINNY_RATIO:
                    drop_skinny += 1
                    continue
                if touches_border and (w < 10 or h < 10):
                    drop_skinny += 1
                    continue
                kept += 1
                kept_pixels += area
                for p in pixels:
                    out[p] = 1
        print("components kept=%d kept_pixels=%d drop_small=%d drop_skinny=%d" %
              (kept, kept_pixels, drop_small, drop_skinny))
        return out

    # --- 圆心和半径估计 ---

    def _t6_estimate_maze_circle(self, black_mask):
        xs, ys = [], []
        for y in range(INPUT_HEIGHT):
            base = y * INPUT_WIDTH
            for x in range(INPUT_WIDTH):
                if black_mask[base + x]:
                    xs.append(x)
                    ys.append(y)
        count = len(xs)
        print("circle black pixels:", count)
        if count < T6_MIN_BLACK_PIXELS:
            print("black pixels too few:", count)
            return None
        minx = self._t6_percentile_value(xs, 1)
        maxx = self._t6_percentile_value(xs, 99)
        miny = self._t6_percentile_value(ys, 1)
        maxy = self._t6_percentile_value(ys, 99)
        w = maxx - minx + 1
        h = maxy - miny + 1
        cx = (minx + maxx) // 2
        cy = (miny + maxy) // 2
        R = max(w, h) // 2 + T6_R_EST_EXTRA
        ratio = w / h if h > 0 else 99
        if ratio < 1.0: ratio = 1.0 / ratio
        print("bbox percentile: minx=%d maxx=%d miny=%d maxy=%d w=%d h=%d ratio=%.2f" %
              (minx, maxx, miny, maxy, w, h, ratio))
        if R < T6_MIN_R or R > T6_MAX_R:
            print("bad radius:", R)
            return None
        if ratio > 2.1:
            print("bad bbox ratio:", ratio)
            return None
        print("circle: cx=%d cy=%d R=%d" % (cx, cy, R))
        return cx, cy, R

    # --- 安全白色通道 ---

    def _t6_build_maze_roi(self, cx, cy, R, roi_shrink):
        roi = bytearray(INPUT_WIDTH * INPUT_HEIGHT)
        rr = R - roi_shrink
        if rr < 10: rr = R
        rr2 = rr * rr
        for y in range(INPUT_HEIGHT):
            base = y * INPUT_WIDTH
            for x in range(INPUT_WIDTH):
                if self._t6_dist2(x, y, cx, cy) <= rr2:
                    roi[base + x] = 1
        return roi

    def _t6_dilate_mask(self, mask, radius):
        if radius <= 0:
            return mask
        out = bytearray(INPUT_WIDTH * INPUT_HEIGHT)
        r2 = radius * radius
        for y in range(INPUT_HEIGHT):
            for x in range(INPUT_WIDTH):
                if mask[self._t6_idx(x, y)] == 0:
                    continue
                x0, x1 = max(0, x - radius), min(INPUT_WIDTH - 1, x + radius)
                y0, y1 = max(0, y - radius), min(INPUT_HEIGHT - 1, y + radius)
                for yy in range(y0, y1 + 1):
                    for xx in range(x0, x1 + 1):
                        if self._t6_dist2(xx, yy, x, y) <= r2:
                            out[self._t6_idx(xx, yy)] = 1
        return out

    def _t6_build_safe_white(self, black_mask, cx, cy, R, safe_margin, roi_shrink):
        roi = self._t6_build_maze_roi(cx, cy, R, roi_shrink)
        danger = self._t6_dilate_mask(black_mask, safe_margin)
        safe = bytearray(INPUT_WIDTH * INPUT_HEIGHT)
        for i in range(INPUT_WIDTH * INPUT_HEIGHT):
            if roi[i] and danger[i] == 0:
                safe[i] = 1
        print("safe_margin:", safe_margin)
        print("roi_shrink:", roi_shrink)
        print("safe pixels:", self._t6_count_mask(safe))
        return safe, danger

    # --- 外环缺口检测 ---

    def _t6_outer_gap_score(self, black_mask, cx, cy, R, deg):
        rad = math.radians(deg)
        c = math.cos(rad)
        s = math.sin(rad)
        r_outer = int(R * (1.0 + T6_OUTER_BAND_OUT_RATIO))
        r_inner = int(R * (1.0 - T6_OUTER_BAND_IN_RATIO))
        if r_inner < 1: r_inner = 1
        black_count, total = 0, 0
        for rr in range(r_inner, r_outer + 1):
            x = int(cx + rr * c)
            y = int(cy + rr * s)
            if not self._t6_in_img(x, y):
                continue
            total += 1
            if black_mask[self._t6_idx(x, y)]:
                black_count += 1
        if total <= 0:
            return 1.0
        return black_count / total

    def _t6_find_outer_gap_angle(self, black_mask, cx, cy, R):
        angles = list(range(0, 360, T6_ANGLE_STEP))
        n = len(angles)
        good = [False] * n
        scores = [0.0] * n
        for i, deg in enumerate(angles):
            s = self._t6_outer_gap_score(black_mask, cx, cy, R, deg)
            scores[i] = s
            good[i] = s < T6_GAP_BLACK_RATIO_TH
        segments = []
        visited_seg = [False] * n
        for i in range(n):
            if not good[i] or visited_seg[i]:
                continue
            seg = []
            j = i
            while good[j] and not visited_seg[j]:
                visited_seg[j] = True
                seg.append(j)
                j = (j + 1) % n
                if j == i: break
            if len(seg) > 0:
                segments.append(seg)
        if len(segments) >= 2:
            first, last = segments[0], segments[-1]
            if 0 in first and (n - 1) in last:
                segments = [last + first] + segments[1:-1]
        best_seg = None
        best_score = 999999
        for seg in segments:
            deg_len = len(seg) * T6_ANGLE_STEP
            if deg_len < T6_GAP_MIN_DEG or deg_len > T6_GAP_MAX_DEG:
                continue
            avg = 0.0
            for k in seg: avg += scores[k]
            avg /= len(seg)
            sc = avg * 1000 - deg_len
            if sc < best_score:
                best_score = sc
                best_seg = seg
        if best_seg is None and segments:
            best_seg = max(segments, key=len)
        if best_seg is None:
            print("no outer gap segment")
            return None
        mid_index = best_seg[len(best_seg) // 2] % n
        deg = angles[mid_index]
        print("outer gap angle:", deg, "gap_deg:", len(best_seg) * T6_ANGLE_STEP)
        return deg

    def _t6_find_nearest_safe_around(self, safe_white, x0, y0, max_r):
        best = None
        best_d2 = 999999999
        for r in range(0, max_r + 1):
            for yy in range(y0 - r, y0 + r + 1):
                for xx in range(x0 - r, x0 + r + 1):
                    if not self._t6_in_img(xx, yy):
                        continue
                    if safe_white[self._t6_idx(xx, yy)]:
                        d = self._t6_dist2(xx, yy, x0, y0)
                        if d < best_d2:
                            best_d2 = d
                            best = (xx, yy)
            if best is not None:
                return best
        return None

    # --- 起点定位 ---

    def _t6_find_start_from_gap(self, safe_white, black_mask, cx, cy, R):
        deg = self._t6_find_outer_gap_angle(black_mask, cx, cy, R)
        if deg is None:
            return None, None
        rad = math.radians(deg)
        c = math.cos(rad)
        s = math.sin(rad)
        display_r = int(R * (1.0 + T6_START_OUT_OFFSET_RATIO))
        display_x = int(cx + display_r * c)
        display_y = int(cy + display_r * s)
        display_x = self._t6_clamp(display_x, 0, INPUT_WIDTH - 1)
        display_y = self._t6_clamp(display_y, 0, INPUT_HEIGHT - 1)
        start_in_min = int(R * T6_START_IN_MIN_RATIO)
        start_in_max = int(R * T6_START_IN_MAX_RATIO)
        bfs_start = None
        for inner in range(start_in_min, start_in_max + 1):
            rr = R - inner
            x = int(cx + rr * c)
            y = int(cy + rr * s)
            if not self._t6_in_img(x, y):
                continue
            if self._t6_is_safe(safe_white, x, y):
                bfs_start = (x, y)
                break
        if bfs_start is None:
            bfs_start = self._t6_find_nearest_safe_around(
                safe_white, display_x, display_y, int(R * 0.25))
        print("display_start:", (display_x, display_y), "bfs_start:", bfs_start)
        return (display_x, display_y), bfs_start

    # --- 终点定位 ---

    def _t6_find_goal_component(self, safe_white, cx, cy, R):
        sr = self._t6_adaptive_center_search_r(R)
        visited = bytearray(INPUT_WIDTH * INPUT_HEIGHT)
        best_goal = None
        best_score = 999999999
        x0 = max(0, cx - sr)
        x1 = min(INPUT_WIDTH - 1, cx + sr)
        y0 = max(0, cy - sr)
        y1 = min(INPUT_HEIGHT - 1, cy + sr)
        for y in range(y0, y1 + 1):
            for x in range(x0, x1 + 1):
                p0 = self._t6_idx(x, y)
                if visited[p0] or safe_white[p0] == 0:
                    continue
                q = [p0]
                visited[p0] = 1
                head = 0
                pixels = []
                sx, sy = 0, 0
                while head < len(q):
                    cur = q[head]
                    head += 1
                    px = cur % INPUT_WIDTH
                    py = cur // INPUT_WIDTH
                    if self._t6_dist2(px, py, cx, cy) > sr * sr:
                        continue
                    pixels.append(cur)
                    sx += px
                    sy += py
                    for dx, dy in T6_DIR4:
                        nx, ny = px + dx, py + dy
                        if not self._t6_in_img(nx, ny):
                            continue
                        if nx < x0 or nx > x1 or ny < y0 or ny > y1:
                            continue
                        ni = self._t6_idx(nx, ny)
                        if visited[ni] or safe_white[ni] == 0:
                            continue
                        visited[ni] = 1
                        q.append(ni)
                area = len(pixels)
                if area < T6_CENTER_COMPONENT_MIN_AREA:
                    continue
                gx = sx // area
                gy = sy // area
                if not self._t6_is_safe(safe_white, gx, gy):
                    near = self._t6_find_nearest_safe_around(safe_white, gx, gy, 10)
                    if near is None:
                        continue
                    gx, gy = near
                score = self._t6_dist2(gx, gy, cx, cy) - area
                if score < best_score:
                    best_score = score
                    best_goal = (gx, gy)
        if best_goal is None:
            best_goal = self._t6_find_nearest_safe_around(safe_white, cx, cy, sr)
        print("goal:", best_goal, "search_r:", sr)
        return best_goal

    # --- BFS 路径 ---

    def _t6_bfs_path(self, safe_white, start, goal):
        if start is None or goal is None:
            return None
        sx, sy = start
        gx, gy = goal
        if not self._t6_is_safe(safe_white, sx, sy):
            near = self._t6_find_nearest_safe_around(safe_white, sx, sy, 20)
            if near is None: return None
            sx, sy = near
            start = near
        if not self._t6_is_safe(safe_white, gx, gy):
            near = self._t6_find_nearest_safe_around(safe_white, gx, gy, 20)
            if near is None: return None
            gx, gy = near
            goal = near
        total = INPUT_WIDTH * INPUT_HEIGHT
        visited = bytearray(total)
        parent = [-1] * total
        q = []
        head = 0
        start_i = self._t6_idx(sx, sy)
        visited[start_i] = 1
        q.append(start_i)
        goal_i = -1
        tol2 = T6_GOAL_TOL * T6_GOAL_TOL
        while head < len(q):
            cur = q[head]
            head += 1
            x = cur % INPUT_WIDTH
            y = cur // INPUT_WIDTH
            if self._t6_dist2(x, y, gx, gy) <= tol2:
                goal_i = cur
                break
            for dx, dy in T6_DIR8:
                nx, ny = x + dx, y + dy
                if not self._t6_in_img(nx, ny):
                    continue
                ni = self._t6_idx(nx, ny)
                if visited[ni]:
                    continue
                if safe_white[ni] == 0:
                    continue
                if dx != 0 and dy != 0:
                    if not self._t6_is_safe(safe_white, x + dx, y):
                        continue
                    if not self._t6_is_safe(safe_white, x, y + dy):
                        continue
                visited[ni] = 1
                parent[ni] = cur
                q.append(ni)
        if goal_i < 0:
            print("BFS failed, visited:", len(q))
            return None
        path = []
        cur = goal_i
        while cur != -1:
            x = cur % INPUT_WIDTH
            y = cur // INPUT_WIDTH
            path.append((x, y))
            if cur == start_i:
                break
            cur = parent[cur]
        path.reverse()
        print("raw path length:", len(path))
        return path

    @staticmethod
    def _t6_smooth_path_los(safe_mask, raw_path):
        """
        视线拉线算法 (Line-of-Sight Smoothing)
        将 BFS 的锯齿路径拉直，剔除冗余点，仅保留直线段的转折角。
        """
        if not raw_path or len(raw_path) <= 2:
            return raw_path

        # 初步降采样以提升计算速度 (每隔 2 个点取样，不影响最终直线精度)
        sampled = raw_path[::2]
        if sampled[-1] != raw_path[-1]:
            sampled.append(raw_path[-1])

        smoothed_path = [sampled[0]]
        curr_idx = 0
        n = len(sampled)

        while curr_idx < n - 1:
            last_visible = curr_idx + 1
            # 从当前点尽力向远处"看"，寻找能直线到达的最远点
            for next_idx in range(curr_idx + 2, n):
                x0, y0 = sampled[curr_idx]
                x1, y1 = sampled[next_idx]

                # Bresenham 极速直线光线追踪算法
                dx = abs(x1 - x0)
                dy = abs(y1 - y0)
                sx = 1 if x0 < x1 else -1
                sy = 1 if y0 < y1 else -1
                err = dx - dy

                x, y = x0, y0
                is_safe_line = True

                while True:
                    # 如果视线撞到了墙壁 (不在 safe_mask 内)，视线被阻挡
                    if safe_mask[y, x] == 0:
                        is_safe_line = False
                        break
                    if x == x1 and y == y1:
                        break
                    e2 = 2 * err
                    if e2 > -dy:
                        err -= dy
                        x += sx
                    if e2 < dx:
                        err += dx
                        y += sy

                if is_safe_line:
                    last_visible = next_idx
                else:
                    break  # 撞墙了，退回到上一个能看见的点

            smoothed_path.append(sampled[last_visible])
            curr_idx = last_visible

        return smoothed_path

    # --- 路点生成 ---

    def _t6_make_output_waypoints(self, display_start, bfs_start, goal, raw_path):
        points = []
        if display_start is not None:
            points.append(("START_OUT", display_start[0], display_start[1]))
        if bfs_start is not None:
            points.append(("START_IN", bfs_start[0], bfs_start[1]))
        if raw_path is not None and len(raw_path) > 0:
            p_index = 0
            for i in range(len(raw_path)):
                x, y = raw_path[i]
                if bfs_start is not None and x == bfs_start[0] and y == bfs_start[1]:
                    continue
                if goal is not None and x == goal[0] and y == goal[1]:
                    continue
                points.append(("P", p_index, x, y))
                p_index += 1
        if goal is not None:
            points.append(("END", goal[0], goal[1]))
        return points

    # --- 整体求解（原版 margin 降级尝试） ---

    def _t6_solve_maze_logic(self, black_mask, cx, cy, R):
        roi_shrink = self._t6_adaptive_roi_shrink(R)
        base_margin = self._t6_adaptive_safe_margin(R)
        margins = []
        for m in [base_margin, base_margin - 1, 1, 0]:
            if m < 0: continue
            if m not in margins: margins.append(m)
        print("margin try list:", margins)
        for safe_margin in margins:
            print("try safe_margin:", safe_margin)
            safe_white, danger = self._t6_build_safe_white(
                black_mask, cx, cy, R, safe_margin, roi_shrink)
            display_start, bfs_start = self._t6_find_start_from_gap(
                safe_white, black_mask, cx, cy, R)
            if display_start is None or bfs_start is None:
                print("start failed with margin:", safe_margin)
                continue
            goal = self._t6_find_goal_component(safe_white, cx, cy, R)
            if goal is None:
                print("goal failed with margin:", safe_margin)
                continue
            path = self._t6_bfs_path(safe_white, bfs_start, goal)
            if path is None:
                print("path failed with margin:", safe_margin)
                continue
            return display_start, bfs_start, goal, path, safe_white, safe_margin, roi_shrink
        return None

    # ==================================================================
    # 赛题六：迷宫识别与路径导航
    # ==================================================================

    def task_6(self, img):
        # ---- ① 状态初始化 ----
        if getattr(self, '_t6_last_task', -1) != self.current_task or \
           getattr(self, '_need_reset', False):
            self._t6_last_task = self.current_task
            self._need_reset = False
            self._t6_state = 'WAIT_CENTER'
            self._t6_board_cx = -1
            self._t6_board_cy = -1
            self._t6_waypoints = []
            self._t6_wpt_idx = 0
            self._t6_path = []
            self._t6_path_idx = 0
            self._t6_wait_ms = 0
            self._t6_laser_cx = INPUT_WIDTH // 2
            self._t6_laser_cy = INPUT_HEIGHT // 2
            self._t6_laser_lost_cnt = 999  # 初始设为丢失，开启全图搜索
            print("[T6] Entered Maze Task. Waiting for laser to lock center...")

        # ---- ② 获取纯净底片 ----
        try:
            clean_frame = self._img_to_opencv(img)
        except Exception:
            return (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)

        # ---- ③ 激光追踪 (多维波门追踪: 形态学 + 运动学 + 距离优先) ----
        laser_cx = self._t6_laser_cx
        laser_cy = self._t6_laser_cy
        has_laser = False
        try:
            r_ch = clean_frame[:, :, 2]
            g_ch = clean_frame[:, :, 1]
            red_diff = cv2.subtract(r_ch, g_ch)
            _, diff_mask = cv2.threshold(red_diff, 50, 255, cv2.THRESH_BINARY)
            gray_l = cv2.cvtColor(clean_frame, cv2.COLOR_BGR2GRAY)
            _, white_mask = cv2.threshold(gray_l, 245, 255, cv2.THRESH_BINARY)
            bright_mask = cv2.bitwise_or(diff_mask, white_mask)
            cnts, _ = cv2.findContours(bright_mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
            if cnts:
                candidates = []
                for c in cnts:
                    area = cv2.contourArea(c)
                    # 调优1: 面积 0~50, 包容过曝光晕, 滤除白炽灯
                    if 0 <= area <= 200:
                        x, y, w, h = cv2.boundingRect(c)
                        aspect_ratio = float(w) / max(h, 1)
                        # 调优2: 长宽比 0.2~5.0, 包容高速拖影
                        if 0.2 <= aspect_ratio <= 5.0:
                            M = cv2.moments(c)
                            if M["m00"] > 0:
                                cx = int(M["m10"] / M["m00"])
                                cy = int(M["m01"] / M["m00"])
                                candidates.append((area, cx, cy))

                if candidates:
                    if self._t6_laser_lost_cnt < 5:
                        # 调优3: 运动学波门放宽至 80px, 距离优先
                        best_cand = None
                        min_dist = 9999
                        for cand in candidates:
                            dist = math.hypot(cand[1] - self._t6_laser_cx,
                                              cand[2] - self._t6_laser_cy)
                            if dist < 80 and dist < min_dist:
                                min_dist = dist
                                best_cand = cand

                        if best_cand:
                            laser_cx, laser_cy = best_cand[1], best_cand[2]
                            has_laser = True

                    if not has_laser:
                        # 调优4: 搜索模式取最大面积 (形态学已滤除白炽灯)
                        best_cand = max(candidates, key=lambda v: v[0])
                        laser_cx, laser_cy = best_cand[1], best_cand[2]
                        has_laser = True

            # 状态更新
            if has_laser:
                if self._t6_laser_lost_cnt < 5:
                    laser_cx = int(0.6 * laser_cx + 0.4 * self._t6_laser_cx)
                    laser_cy = int(0.6 * laser_cy + 0.4 * self._t6_laser_cy)
                self._t6_laser_cx = laser_cx
                self._t6_laser_cy = laser_cy
                self._t6_laser_lost_cnt = 0
            else:
                self._t6_laser_lost_cnt += 1
        except Exception as e:
            print("[T6] laser error:", e)
        if has_laser:
            img.draw_circle(laser_cx, laser_cy, 8,
                            color=image.COLOR_RED, thickness=2)

        # ---- ④ 状态机 ----
        p0 = 0
        target_x, target_y = INPUT_WIDTH // 2, INPUT_HEIGHT // 2

        # ===== WAIT_CENTER：锁定物理白板中心 =====
        if self._t6_state == 'WAIT_CENTER':
            if has_laser:
                self._t6_board_cx = laser_cx
                self._t6_board_cy = laser_cy
                self._t6_state = 'SOLVING'
                print("[T6] Center Locked at ({}, {}). Solving...".format(
                    laser_cx, laser_cy))
            p0, target_x, target_y = 0, INPUT_WIDTH // 2, INPUT_HEIGHT // 2

        # ===== SOLVING：OpenCV 白化掩膜 + 原版 Python 解算 =====
        elif self._t6_state == 'SOLVING':
            try:
                gray = cv2.cvtColor(clean_frame, cv2.COLOR_BGR2GRAY)

                # 1. OpenCV 极速白化掩膜：激光锁定中心 150px 外全部涂白
                roi_mask = np.zeros(gray.shape, dtype=np.uint8)
                cv2.circle(roi_mask, (self._t6_board_cx, self._t6_board_cy),
                           T6_ROI_RADIUS, 255, -1)
                bg_white = cv2.bitwise_not(roi_mask)
                gray_roi = cv2.bitwise_or(gray, bg_white)

                # 2. 导出纯净 1D 字节流给原版 Python 代码
                gray_bytes = gray_roi.tobytes()

                # 3. 完全调用原版 newmain.py 核心逻辑
                black_mask = self._t6_build_black_mask(gray_bytes)
                if black_mask is None:
                    raise ValueError("GRAY FAIL")

                black_mask = self._t6_clean_black_mask(black_mask)
                black_mask = self._t6_filter_black_components(black_mask)

                circle = self._t6_estimate_maze_circle(black_mask)
                if circle is None:
                    raise ValueError("NO MAZE")
                cx, cy, R = circle

                # 原版自适应尝试不同 margin 的 solve_maze 逻辑
                result = self._t6_solve_maze_logic(black_mask, cx, cy, R)
                if result is None:
                    raise ValueError("NO PATH")

                display_start, bfs_start, goal, raw_path, safe_white, safe_margin, roi_shrink = result

                # 【核心修改】：用高阶视线算法替换原有的简单抽稀
                # 此时 raw_path 是几百个锯齿点，smooth_path 只有几个干净的直线折点
                smooth_path = self._t6_smooth_path_los(safe_white, raw_path)

                # 4. 保存迷宫参数 + 生成路径点
                self._t6_maze_cx = cx
                self._t6_maze_cy = cy
                self._t6_maze_R = R

                # 将 smooth_path 喂给生成函数
                self._t6_waypoints = self._t6_make_output_waypoints(
                    display_start, bfs_start, goal, smooth_path)

                # 构建 flat path 用于导航
                self._t6_path = [(w[-2], w[-1]) for w in self._t6_waypoints]
                self._t6_path_idx = 0
                self._t6_state = 'TO_START'
                print("[T6] Solved! Original points: {}, Smoothed points: {} (Margin={})".format(
                    len(raw_path), len(self._t6_path), safe_margin))

            except Exception as e:
                print("[T6] SOLVING error:", e)
                # 求解失败时重置状态，等待重新锁定中心
                self._t6_state = 'WAIT_CENTER'

            p0, target_x, target_y = 0, INPUT_WIDTH // 2, INPUT_HEIGHT // 2

        # ---- ⑥ 动态引航逻辑 (单时钟源主从架构) ----
        p0 = 0
        target_x, target_y = INPUT_WIDTH // 2, INPUT_HEIGHT // 2

        if self._t6_state in ['TO_START', 'HOLD_START', 'NAVIGATING', 'TO_CENTER', 'HOLD_CENTER'] and self._t6_path:
            target_x, target_y = self._t6_path[self._t6_path_idx]
            img.draw_circle(target_x, target_y, 8, color=image.COLOR_YELLOW, thickness=-1)

            dist = math.hypot(laser_cx - target_x, laser_cy - target_y) if has_laser else 999
            now_ms = time.ticks_ms()

            # 1. 前往起点
            if self._t6_state == 'TO_START':
                p0 = 2  # 指令: 移动
                if has_laser and dist < 15:
                    self._t6_state = 'HOLD_START'
                    self._t6_wait_start_ms = now_ms  # 记录锁死时刻

            # 2. 起点驻留与鸣笛 (唯一计时器)
            elif self._t6_state == 'HOLD_START':
                p0 = 5  # 指令: 立正并鸣笛
                # 无视激光抖动，死等 2000ms
                if (now_ms - self._t6_wait_start_ms) >= 2000:
                    self._t6_state = 'NAVIGATING'
                    self._t6_path_idx = 1

            # 3. 迷宫内巡航
            elif self._t6_state == 'NAVIGATING':
                p0 = 2  # 指令: 移动
                if has_laser and dist < 5: # 宽容切角
                    self._t6_path_idx += 1
                    if self._t6_path_idx >= len(self._t6_path) - 1:
                        self._t6_state = 'TO_CENTER'
                        self._t6_path_idx = len(self._t6_path) - 1

            # 4. 前往终点
            elif self._t6_state == 'TO_CENTER':
                p0 = 2  # 指令: 移动
                if has_laser and dist < 15:
                    self._t6_state = 'HOLD_CENTER'
                    self._t6_wait_start_ms = now_ms

            # 5. 终点驻留与鸣笛
            elif self._t6_state == 'HOLD_CENTER':
                p0 = 5  # 指令: 立正并鸣笛
                if (now_ms - self._t6_wait_start_ms) >= 2000:
                    self._t6_state = 'DONE'

        elif self._t6_state == 'DONE':
            p0 = 4

        # ---- ⑤ 可视化路径 ----
        if self._t6_path and self._t6_state not in ('WAIT_CENTER', 'SOLVING'):
            for i in range(len(self._t6_path) - 1):
                img.draw_line(self._t6_path[i][0], self._t6_path[i][1],
                              self._t6_path[i + 1][0], self._t6_path[i + 1][1],
                              color=image.COLOR_BLUE, thickness=2)
            # 起点绿圈
            img.draw_circle(self._t6_path[0][0], self._t6_path[0][1], 8,
                            color=image.COLOR_GREEN, thickness=2)
            # 终点红圈
            img.draw_circle(self._t6_path[-1][0], self._t6_path[-1][1], 8,
                            color=image.COLOR_RED, thickness=2)
            # 圆心十字准星 (品红 = 255,0,255)
            if hasattr(self, '_t6_maze_cx') and hasattr(self, '_t6_maze_cy'):
                cx, cy = self._t6_maze_cx, self._t6_maze_cy
                img.draw_line(cx - 10, cy, cx + 10, cy,
                              color=image.Color.from_rgb(255, 0, 255), thickness=1)
                img.draw_line(cx, cy - 10, cx, cy + 10,
                              color=image.Color.from_rgb(255, 0, 255), thickness=1)
            # 迷宫外圆边框
            if hasattr(self, '_t6_maze_R'):
                img.draw_circle(self._t6_maze_cx, self._t6_maze_cy,
                                self._t6_maze_R,
                                color=image.COLOR_BLUE, thickness=2)
            # 白化掩膜边界
            if hasattr(self, '_t6_board_cx') and self._t6_board_cx != -1:
                img.draw_circle(self._t6_board_cx, self._t6_board_cy,
                                T6_ROI_RADIUS,
                                color=image.Color.from_rgb(255, 0, 255), thickness=1)

        p1 = map_coord(target_x, INPUT_WIDTH)
        p2 = map_coord(target_y, INPUT_HEIGHT)
        p3 = map_coord(laser_cx, INPUT_WIDTH)
        p4 = map_coord(laser_cy, INPUT_HEIGHT)

        img.draw_string(4, INPUT_HEIGHT - 16, f"T6:{self._t6_state[:4]} W={self._t6_path_idx}/{len(self._t6_path)}", color=image.COLOR_YELLOW)

        return (p0, p1, p2, p3, p4, 0, 0, 0, 0, 0, 0)


    def task_8(self, img):
        """
        调试任务：纯激光光斑识别 + 可视化 (多维波门追踪)

        仅运行激光检测，忽略动物检测。
        LCD 显示光斑坐标、面积、形态学命中数。
        """
        laser_cx = laser_cy = 0
        has_laser = False
        mask_pixels = 0
        largest_area = 0

        try:
            frame = self._img_to_opencv(img)

            r_ch = frame[:, :, 2]
            g_ch = frame[:, :, 1]
            red_diff = cv2.subtract(r_ch, g_ch)
            _, diff_mask = cv2.threshold(red_diff, 120, 255, cv2.THRESH_BINARY)
            gray_l = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            _, white_mask = cv2.threshold(gray_l, 245, 255, cv2.THRESH_BINARY)
            bright_mask = cv2.bitwise_or(diff_mask, white_mask)

            mask_pixels = cv2.countNonZero(bright_mask)

            contours, _ = cv2.findContours(
                bright_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if contours:
                candidates = []
                for c in contours:
                    area = cv2.contourArea(c)
                    if 3 <= area <= 80:
                        x, y, w, h = cv2.boundingRect(c)
                        aspect_ratio = float(w) / max(h, 1)
                        if 0.4 <= aspect_ratio <= 2.5:
                            M = cv2.moments(c)
                            if M["m00"] > 0:
                                cx = int(M["m10"] / M["m00"])
                                cy = int(M["m01"] / M["m00"])
                                candidates.append((area, cx, cy))

                if candidates:
                    # 搜索模式: 取面积最接近 15 的候选点
                    best_cand = min(candidates,
                                    key=lambda v: abs(v[0] - 15))
                    largest_area = best_cand[0]
                    laser_cx, laser_cy = best_cand[1], best_cand[2]
                    has_laser = True
        except Exception as e:
            print("[T8] laser detect error:", e)

        # 标注
        if has_laser:
            img.draw_circle(laser_cx, laser_cy, 12, color=image.COLOR_RED, thickness=2)
            img.draw_circle(laser_cx, laser_cy, 2,  color=image.COLOR_RED, thickness=-1)
            print("[T8] LASER at ({},{}) area={:.0f} mask_px={}".format(
                  laser_cx, laser_cy, largest_area, mask_pixels))
        else:
            print("[T8] no laser | mask_px={}".format(mask_pixels))

        img.draw_string(4, INPUT_HEIGHT - 16,
                        "T8:Laser{} ({},{}) a={:.0f} m={}".format(
                        "ON" if has_laser else "OFF",
                        laser_cx, laser_cy,
                        largest_area, mask_pixels),
                        color=image.COLOR_RED if has_laser else image.COLOR_YELLOW)
        return (0, 0, 0, 0, 0)


    # ==================================================================
    # 主循环 — 状态机任务路由
    # ==================================================================

    def run(self):
        """
        主循环：
          1. 非阻塞读取 STM32 任务切换指令 → 更新 current_task
          2. 根据 current_task 调用对应处理函数
          3. 10Hz 限频发送结果帧给 STM32
          4. 推送画面到 MaixVision 显示
        """
        print("[EDC] === entering main loop, task={} ===".format(self.current_task))

        self.last_send_ticks = time.ticks_ms()

        while not app.need_exit():
            # ---- ① 读取摄像头帧 ----
            img = self.cam.read()

            # ---- ② 非阻塞检查 STM32 任务切换指令 ----
            new_task = self.recv_stm32_command()
            if new_task is not None and 1 <= new_task <= 8:
                if new_task != self.current_task:
                    print("[EDC] task switch: {} → {}".format(
                        self.current_task, new_task
                    ))
                    self.current_task = new_task
                    self._need_reset = True   # 通知所有任务：刚切换，需要重新初始化掩膜

            # ---- ②½ 掩膜重置指令 (S13 按键触发) ----
            if getattr(self, '_reset_mask_pending', False):
                self._reset_mask_pending = False
                # 清空 task 4 和 task 5 的掩膜中心
                self._t4_board_cx = -1
                self._t4_board_cy = -1
                self._t5_board_cx = -1
                self._t5_board_cy = -1
                self._need_reset = True
                print("[EDC] Mask cleared by S13. Will re-lock on next laser sight.")

            # ---- ③ 根据当前任务调用对应处理函数 ----
            task_map = {
                0: self.task_0,      # 空闲，不执行任何操作
                1: self.task_1,
                2: self.task_2,
                3: self.task_3,
                4: self.task_4,
                5: self.task_5,
                6: self.task_6,
                8: self.task_8,      # 激光光斑调试
            }

            handler = task_map.get(self.current_task, self.task_0)
            result = handler(img)

            # ---- ④ 在画面上叠加当前任务号 ----
            img.draw_string(2, 2,
                            "Task:{}".format(self.current_task),
                            color=image.COLOR_WHITE)

            # ---- ⑤ 10Hz 限频发送结果帧（兼容 5/11 元组） ----
            now_ticks = time.ticks_ms()
            elapsed = now_ticks - self.last_send_ticks
            if elapsed < 0:
                elapsed += 0x100000000

            if elapsed >= SEND_INTERVAL_MS:
                payload = list(result)
                if len(payload) < 11:
                    payload.extend([0] * (11 - len(payload)))
                if any(payload):
                    self.send_result_frame(*payload)
                    self.last_send_ticks = now_ticks

            # ---- ⑥ 推送到 MaixVision ----
            display.send_to_maixvision(img)

            # ---- ⑦ 统计日志（每 30 帧） ----
            self.frame_id += 1
            if self.frame_id % 30 == 0:
                print("[EDC] frames={}, task={}".format(
                    self.frame_id, self.current_task
                ))
                time.sleep_ms(1)

        print("[EDC] exit requested")


# =============================================================================
# 入口
# =============================================================================

if __name__ == "__main__":
    vision = EDC_Vision_System()

    # 阶段一：初始化（模型在循环外加载）
    vision.init_models()
    vision.init_camera()
    vision.init_serial()

    # 阶段二：进入主循环
    vision.run()
