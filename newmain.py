# -*- coding: utf-8 -*-
"""
MAXIcam Pro / MaixCam - 迷宫识别与路径规划 main.py
版本：第五版-安全路径优化 + 路径点输出版

功能：
1. 摄像头分辨率：320×320；
2. 拍照前有实时预览，方便对准迷宫；
3. 灰度阈值识别黑色迷宫墙壁；
4. 自动估计迷宫圆心和半径；
5. 自动寻找外环入口 START_OUT；
6. 自动寻找进入迷宫的安全起点 START_IN；
7. 自动寻找中心终点 END；
8. BFS 规划从入口到中心的路径；
9. 黑色墙壁膨胀后再规划路径，让路线尽量远离黑边；
10. 生成最终路径点坐标，并在终端打印；
11. 在图像上用黄色点显示最终输出路径点；
12. 不使用 YOLO、不使用 .mud 模型、不需要训练。
"""

from maix import camera, display, image, app, time
import math


# =========================================================
# 一、可调参数区
# =========================================================

IMG_W = 320
IMG_H = 320

# 预览时间
ALIGN_SECONDS = 6
PREVIEW_DELAY_MS = 120

# 黑色阈值：远一点、模糊一点时可以调大到 100~115
BLACK_TH = 95

# 黑色像素太少则认为没有识别到迷宫
MIN_BLACK_PIXELS = 1200

# 连通域过滤参数
COMPONENT_MIN_AREA = 50
BORDER_IGNORE = 4
SKINNY_RATIO = 4.5

# 圆半径合理范围，320×320 下可稍微放宽
MIN_R = 35
MAX_R = 175
R_EST_EXTRA = 4

# 外圆 ROI 收缩，防止路径跑到迷宫外白色背景
ROI_SHRINK_MIN = 3
ROI_SHRINK_MAX = 8

# =========================================================
# 安全边界参数：越大，路径离黑边越远
# =========================================================
SAFE_MARGIN_FAR = 2       # 迷宫较远、R 较小时使用
SAFE_MARGIN_MID = 3       # 中等大小迷宫使用
SAFE_MARGIN_NEAR = 4      # 迷宫较近、R 较大时使用

# 中心终点搜索
CENTER_SEARCH_RATIO = 0.36
CENTER_SEARCH_MIN = 24
CENTER_SEARCH_MAX = 65
CENTER_COMPONENT_MIN_AREA = 12

# 外环入口检测参数
ANGLE_STEP = 2                    # 角度扫描步长
OUTER_BAND_IN_RATIO = 0.18         # 外环检测向内扫描宽度，占 R 的比例
OUTER_BAND_OUT_RATIO = 0.02        # 外环检测允许略向外扫描
GAP_BLACK_RATIO_TH = 0.25          # 某角度外环黑色占比小于该值，认为是缺口
GAP_MIN_DEG = 8                    # 最小缺口角度
GAP_MAX_DEG = 80                   # 最大缺口角度，太大一般是误判

# 起点位置
START_OUT_OFFSET_RATIO = 0.03      # 显示的 S 可以略在外圆外一点

# BFS 实际起点从外圆向内找，不能太贴外环黑边
START_IN_MIN_RATIO = 0.07
START_IN_MAX_RATIO = 0.32

# BFS
GOAL_TOL = 3
PATH_STEP = 8

# =========================================================
# 路径点输出参数
# =========================================================
# 用 raw_path 每隔几个点取一个作为最终路径点。
# 数值越小，路径点越密，后续激光走得越安全，但点数更多。
WAYPOINT_STEP = 4

# 是否在图像上额外画出最终输出的路径点
DRAW_WAYPOINTS = True


# =========================================================
# 二、颜色定义
# =========================================================

RED = image.Color.from_rgb(255, 0, 0)
GREEN = image.Color.from_rgb(0, 255, 0)
BLUE = image.Color.from_rgb(0, 0, 255)
YELLOW = image.Color.from_rgb(255, 255, 0)
WHITE = image.Color.from_rgb(255, 255, 255)
BLACK = image.Color.from_rgb(0, 0, 0)
CYAN = image.Color.from_rgb(0, 255, 255)

DIR4 = [(-1, 0), (1, 0), (0, -1), (0, 1)]

DIR8 = [
    (-1, 0), (1, 0), (0, -1), (0, 1),
    (-1, -1), (1, -1), (-1, 1), (1, 1)
]


# =========================================================
# 三、基础函数
# =========================================================

def sleep_ms(ms):
    try:
        time.sleep_ms(ms)
    except Exception:
        time.sleep(ms / 1000.0)


def idx(x, y):
    return y * IMG_W + x


def in_img(x, y):
    return 0 <= x < IMG_W and 0 <= y < IMG_H


def dist2(x1, y1, x2, y2):
    dx = x1 - x2
    dy = y1 - y2
    return dx * dx + dy * dy


def count_mask(mask):
    c = 0
    for v in mask:
        if v:
            c += 1
    return c


def clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def is_safe(safe_white, x, y):
    if not in_img(x, y):
        return False
    return safe_white[idx(x, y)] == 1


def adaptive_safe_margin(R):
    """
    根据迷宫半径自适应安全边界。

    R 较小时，迷宫在图像中较小，通道像素较窄；
    R 较大时，迷宫在图像中较大，可以使用更大的安全边界。

    solve_maze() 会优先尝试 base_margin + 1，
    所以实际使用的 SM 可能比这里返回值更大。
    """
    if R < 75:
        return 1
    elif R < 105:
        return SAFE_MARGIN_FAR
    elif R < 140:
        return SAFE_MARGIN_MID
    else:
        return SAFE_MARGIN_NEAR


def adaptive_roi_shrink(R):
    s = int(R * 0.04)
    return clamp(s, ROI_SHRINK_MIN, ROI_SHRINK_MAX)


def adaptive_center_search_r(R):
    s = int(R * CENTER_SEARCH_RATIO)
    return clamp(s, CENTER_SEARCH_MIN, CENTER_SEARCH_MAX)


# =========================================================
# 四、摄像头与显示
# =========================================================

def init_camera_display():
    disp = display.Display()
    cam = camera.Camera(IMG_W, IMG_H)
    return cam, disp


def draw_preview(img, remain):
    try:
        img.draw_rect(0, 0, IMG_W, 42, BLACK, thickness=-1)
        img.draw_string(6, 5, "Align maze in view", WHITE, scale=1)
        img.draw_string(6, 22, "Capture after %ds" % remain, GREEN, scale=1)
        img.draw_cross(IMG_W // 2, IMG_H // 2, CYAN, size=8, thickness=1)
    except Exception as e:
        print("preview draw failed:", e)
    return img


def preview_and_capture(cam, disp):
    print("Preview start, please align maze...")

    for remain in range(ALIGN_SECONDS, 0, -1):
        loops = max(1, int(1000 / PREVIEW_DELAY_MS))
        for _ in range(loops):
            img = cam.read()
            if img is not None:
                disp.show(draw_preview(img, remain))
            sleep_ms(PREVIEW_DELAY_MS)

    img = None
    for _ in range(5):
        img = cam.read()
        sleep_ms(60)

    print("Captured clean frame")
    return img


# =========================================================
# 五、黑色墙壁识别
# =========================================================

def get_gray_bytes(img):
    try:
        gray_img = img.to_format(image.Format.FMT_GRAYSCALE)
        return gray_img.to_bytes()
    except Exception as e:
        print("gray convert failed:", e)
        return None


def build_black_mask(img):
    gray = get_gray_bytes(img)
    if gray is None:
        return None

    mask = bytearray(IMG_W * IMG_H)
    n = min(len(gray), IMG_W * IMG_H)

    for i in range(n):
        if gray[i] < BLACK_TH:
            mask[i] = 1

    print("raw black pixels:", count_mask(mask))
    return mask


def clean_black_mask(mask):
    """
    去掉真正孤立的黑点。
    不做强腐蚀，避免远距离迷宫黑墙断裂。
    """
    out = bytearray(IMG_W * IMG_H)

    for y in range(1, IMG_H - 1):
        for x in range(1, IMG_W - 1):
            p = idx(x, y)
            if mask[p] == 0:
                continue

            cnt = 0
            for dx, dy in DIR8:
                if mask[idx(x + dx, y + dy)]:
                    cnt += 1

            if cnt >= 1:
                out[p] = 1

    print("clean black pixels:", count_mask(out))
    return out


def filter_black_components(mask):
    """
    连通域过滤：
    删除小噪声、贴边细长黑条；
    不删除可能靠近边缘的迷宫主体。
    """
    visited = bytearray(IMG_W * IMG_H)
    out = bytearray(IMG_W * IMG_H)

    kept = 0
    drop_small = 0
    drop_skinny = 0
    kept_pixels = 0

    for y in range(IMG_H):
        for x in range(IMG_W):
            p0 = idx(x, y)

            if mask[p0] == 0 or visited[p0]:
                continue

            q = [p0]
            visited[p0] = 1
            head = 0
            pixels = []

            minx = x
            maxx = x
            miny = y
            maxy = y

            while head < len(q):
                cur = q[head]
                head += 1

                px = cur % IMG_W
                py = cur // IMG_W
                pixels.append(cur)

                if px < minx:
                    minx = px
                if px > maxx:
                    maxx = px
                if py < miny:
                    miny = py
                if py > maxy:
                    maxy = py

                for dx, dy in DIR4:
                    nx = px + dx
                    ny = py + dy

                    if not in_img(nx, ny):
                        continue

                    ni = idx(nx, ny)

                    if visited[ni] or mask[ni] == 0:
                        continue

                    visited[ni] = 1
                    q.append(ni)

            area = len(pixels)
            w = maxx - minx + 1
            h = maxy - miny + 1

            if area < COMPONENT_MIN_AREA:
                drop_small += 1
                continue

            touches_border = (
                minx <= BORDER_IGNORE or
                miny <= BORDER_IGNORE or
                maxx >= IMG_W - 1 - BORDER_IGNORE or
                maxy >= IMG_H - 1 - BORDER_IGNORE
            )

            ratio = w / h if h > 0 else 99
            if ratio < 1.0:
                ratio = 1.0 / ratio

            if touches_border and ratio > SKINNY_RATIO:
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


# =========================================================
# 六、圆心和半径估计
# =========================================================

def percentile_value(values, percent):
    if not values:
        return 0

    values.sort()
    n = len(values)
    k = int(n * percent / 100)

    if k < 0:
        k = 0
    if k >= n:
        k = n - 1

    return values[k]


def estimate_maze_circle(black_mask):
    """
    圆心确定方法：
    1. 提取所有黑色墙壁像素；
    2. 用 1% 和 99% 百分位得到黑色区域边界，降低离群噪声影响；
    3. 用边界中心作为圆心；
    4. 用宽高较大值的一半作为半径。
    """
    xs = []
    ys = []

    for y in range(IMG_H):
        base = y * IMG_W
        for x in range(IMG_W):
            if black_mask[base + x]:
                xs.append(x)
                ys.append(y)

    count = len(xs)
    print("circle black pixels:", count)

    if count < MIN_BLACK_PIXELS:
        print("black pixels too few:", count)
        return None

    minx = percentile_value(xs, 1)
    maxx = percentile_value(xs, 99)
    miny = percentile_value(ys, 1)
    maxy = percentile_value(ys, 99)

    w = maxx - minx + 1
    h = maxy - miny + 1

    cx = (minx + maxx) // 2
    cy = (miny + maxy) // 2
    R = max(w, h) // 2 + R_EST_EXTRA

    ratio = w / h if h > 0 else 99
    if ratio < 1.0:
        ratio = 1.0 / ratio

    print("bbox percentile: minx=%d maxx=%d miny=%d maxy=%d w=%d h=%d ratio=%.2f" %
          (minx, maxx, miny, maxy, w, h, ratio))

    if R < MIN_R or R > MAX_R:
        print("bad radius:", R)
        return None

    if ratio > 2.1:
        print("bad bbox ratio:", ratio)
        return None

    print("circle: cx=%d cy=%d R=%d" % (cx, cy, R))
    return cx, cy, R


# =========================================================
# 七、构造安全白色通道
# =========================================================

def build_maze_roi(cx, cy, R, roi_shrink):
    roi = bytearray(IMG_W * IMG_H)
    rr = R - roi_shrink

    if rr < 10:
        rr = R

    rr2 = rr * rr

    for y in range(IMG_H):
        base = y * IMG_W
        for x in range(IMG_W):
            if dist2(x, y, cx, cy) <= rr2:
                roi[base + x] = 1

    return roi


def dilate_mask(mask, radius):
    """
    黑色墙壁膨胀。
    radius 越大，后续路径离黑墙越远。
    """
    if radius <= 0:
        return mask

    out = bytearray(IMG_W * IMG_H)
    r2 = radius * radius

    for y in range(IMG_H):
        for x in range(IMG_W):
            if mask[idx(x, y)] == 0:
                continue

            x0 = max(0, x - radius)
            x1 = min(IMG_W - 1, x + radius)
            y0 = max(0, y - radius)
            y1 = min(IMG_H - 1, y + radius)

            for yy in range(y0, y1 + 1):
                for xx in range(x0, x1 + 1):
                    if dist2(xx, yy, x, y) <= r2:
                        out[idx(xx, yy)] = 1

    return out


def build_safe_white(black_mask, cx, cy, R, safe_margin, roi_shrink):
    roi = build_maze_roi(cx, cy, R, roi_shrink)
    danger = dilate_mask(black_mask, safe_margin)

    safe = bytearray(IMG_W * IMG_H)

    for i in range(IMG_W * IMG_H):
        if roi[i] and danger[i] == 0:
            safe[i] = 1

    print("safe_margin:", safe_margin)
    print("roi_shrink:", roi_shrink)
    print("safe pixels:", count_mask(safe))

    return safe, danger


# =========================================================
# 八、入口 start 定位：外层黑环缺口检测
# =========================================================

def outer_gap_score(black_mask, cx, cy, R, deg):
    """
    判断某个角度方向上，外层黑环是否有缺口。

    做法：
    沿该角度，在外圆附近的一段径向区域采样。
    如果黑色点占比很低，说明这里是外环缺口。
    """
    rad = math.radians(deg)
    c = math.cos(rad)
    s = math.sin(rad)

    r_outer = int(R * (1.0 + OUTER_BAND_OUT_RATIO))
    r_inner = int(R * (1.0 - OUTER_BAND_IN_RATIO))

    if r_inner < 1:
        r_inner = 1

    black_count = 0
    total = 0

    for rr in range(r_inner, r_outer + 1):
        x = int(cx + rr * c)
        y = int(cy + rr * s)

        if not in_img(x, y):
            continue

        total += 1
        if black_mask[idx(x, y)]:
            black_count += 1

    if total <= 0:
        return 1.0

    return black_count / total


def find_outer_gap_angle(black_mask, cx, cy, R):
    """
    扫描 0~360 度，找外环黑色占比最低且连续的角度段。
    返回缺口中心角度。
    """
    angles = list(range(0, 360, ANGLE_STEP))
    n = len(angles)

    good = [False] * n
    scores = [0.0] * n

    for i, deg in enumerate(angles):
        score = outer_gap_score(black_mask, cx, cy, R, deg)
        scores[i] = score
        good[i] = score < GAP_BLACK_RATIO_TH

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

            if j == i:
                break

        if len(seg) > 0:
            segments.append(seg)

    if len(segments) >= 2:
        first = segments[0]
        last = segments[-1]
        if 0 in first and (n - 1) in last:
            merged = last + first
            segments = [merged] + segments[1:-1]

    best_seg = None
    best_score = 999999

    for seg in segments:
        deg_len = len(seg) * ANGLE_STEP

        if deg_len < GAP_MIN_DEG:
            continue

        if deg_len > GAP_MAX_DEG:
            continue

        avg_score = 0.0
        for k in seg:
            avg_score += scores[k]
        avg_score /= len(seg)

        score = avg_score * 1000 - deg_len

        if score < best_score:
            best_score = score
            best_seg = seg

    if best_seg is None and segments:
        best_seg = segments[0]
        for seg in segments:
            if len(seg) > len(best_seg):
                best_seg = seg

    if best_seg is None:
        print("no outer gap segment")
        return None

    mid_index = best_seg[len(best_seg) // 2] % n
    deg = angles[mid_index]

    print("outer gap angle:", deg, "gap_deg:", len(best_seg) * ANGLE_STEP)
    return deg


def find_nearest_safe_around(safe_white, x0, y0, max_r):
    best = None
    best_d2 = 999999999

    for r in range(0, max_r + 1):
        for yy in range(y0 - r, y0 + r + 1):
            for xx in range(x0 - r, x0 + r + 1):
                if not in_img(xx, yy):
                    continue

                if safe_white[idx(xx, yy)]:
                    d = dist2(xx, yy, x0, y0)

                    if d < best_d2:
                        best_d2 = d
                        best = (xx, yy)

        if best is not None:
            return best

    return None


def find_start_from_gap(safe_white, black_mask, cx, cy, R):
    """
    根据外环缺口角度确定起点。
    返回两个点：
    display_start：画在图上的绿色 S，靠外环开口外侧；
    bfs_start：真正用于 BFS 的起点，位于开口内侧安全通道中。
    """
    deg = find_outer_gap_angle(black_mask, cx, cy, R)

    if deg is None:
        return None, None

    rad = math.radians(deg)
    c = math.cos(rad)
    s = math.sin(rad)

    display_r = int(R * (1.0 + START_OUT_OFFSET_RATIO))
    display_x = int(cx + display_r * c)
    display_y = int(cy + display_r * s)

    display_x = clamp(display_x, 0, IMG_W - 1)
    display_y = clamp(display_y, 0, IMG_H - 1)

    start_in_min = int(R * START_IN_MIN_RATIO)
    start_in_max = int(R * START_IN_MAX_RATIO)

    bfs_start = None

    for inner in range(start_in_min, start_in_max + 1):
        rr = R - inner

        x = int(cx + rr * c)
        y = int(cy + rr * s)

        if not in_img(x, y):
            continue

        if is_safe(safe_white, x, y):
            bfs_start = (x, y)
            break

    if bfs_start is None:
        bfs_start = find_nearest_safe_around(safe_white, display_x, display_y, int(R * 0.25))

    print("display_start:", (display_x, display_y), "bfs_start:", bfs_start)

    return (display_x, display_y), bfs_start


# =========================================================
# 九、终点 goal 定位：中心白色连通区域
# =========================================================

def find_goal_component(safe_white, cx, cy, R):
    """
    在圆心附近找白色连通区域。
    选择距离圆心最近的连通区域，并取该区域的质心作为 goal。
    """
    sr = adaptive_center_search_r(R)
    visited = bytearray(IMG_W * IMG_H)

    best_goal = None
    best_score = 999999999

    x0 = max(0, cx - sr)
    x1 = min(IMG_W - 1, cx + sr)
    y0 = max(0, cy - sr)
    y1 = min(IMG_H - 1, cy + sr)

    for y in range(y0, y1 + 1):
        for x in range(x0, x1 + 1):
            p0 = idx(x, y)

            if visited[p0] or safe_white[p0] == 0:
                continue

            q = [p0]
            visited[p0] = 1
            head = 0

            pixels = []
            sx = 0
            sy = 0

            while head < len(q):
                cur = q[head]
                head += 1

                px = cur % IMG_W
                py = cur // IMG_W

                if dist2(px, py, cx, cy) > sr * sr:
                    continue

                pixels.append(cur)
                sx += px
                sy += py

                for dx, dy in DIR4:
                    nx = px + dx
                    ny = py + dy

                    if not in_img(nx, ny):
                        continue

                    if nx < x0 or nx > x1 or ny < y0 or ny > y1:
                        continue

                    ni = idx(nx, ny)

                    if visited[ni] or safe_white[ni] == 0:
                        continue

                    visited[ni] = 1
                    q.append(ni)

            area = len(pixels)

            if area < CENTER_COMPONENT_MIN_AREA:
                continue

            gx = sx // area
            gy = sy // area

            if not is_safe(safe_white, gx, gy):
                near = find_nearest_safe_around(safe_white, gx, gy, 10)
                if near is None:
                    continue
                gx, gy = near

            score = dist2(gx, gy, cx, cy) - area

            if score < best_score:
                best_score = score
                best_goal = (gx, gy)

    if best_goal is None:
        best_goal = find_nearest_safe_around(safe_white, cx, cy, sr)

    print("goal:", best_goal, "search_r:", sr)
    return best_goal


# =========================================================
# 十、BFS 路径规划
# =========================================================

def bfs_path(safe_white, start, goal):
    if start is None or goal is None:
        return None

    sx, sy = start
    gx, gy = goal

    if not is_safe(safe_white, sx, sy):
        near = find_nearest_safe_around(safe_white, sx, sy, 20)
        if near is None:
            return None
        sx, sy = near
        start = near

    if not is_safe(safe_white, gx, gy):
        near = find_nearest_safe_around(safe_white, gx, gy, 20)
        if near is None:
            return None
        gx, gy = near
        goal = near

    total = IMG_W * IMG_H
    visited = bytearray(total)
    parent = [-1] * total

    q = []
    head = 0

    start_i = idx(sx, sy)
    visited[start_i] = 1
    q.append(start_i)

    goal_i = -1
    tol2 = GOAL_TOL * GOAL_TOL

    while head < len(q):
        cur = q[head]
        head += 1

        x = cur % IMG_W
        y = cur // IMG_W

        if dist2(x, y, gx, gy) <= tol2:
            goal_i = cur
            break

        for dx, dy in DIR8:
            nx = x + dx
            ny = y + dy

            if not in_img(nx, ny):
                continue

            ni = idx(nx, ny)

            if visited[ni]:
                continue

            if safe_white[ni] == 0:
                continue

            if dx != 0 and dy != 0:
                if not is_safe(safe_white, x + dx, y):
                    continue
                if not is_safe(safe_white, x, y + dy):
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
        x = cur % IMG_W
        y = cur // IMG_W
        path.append((x, y))

        if cur == start_i:
            break

        cur = parent[cur]

    path.reverse()
    print("raw path length:", len(path))
    return path


def simplify_path(path):
    if path is None or len(path) == 0:
        return None

    simp = []

    for i in range(0, len(path), PATH_STEP):
        simp.append(path[i])

    if simp[-1] != path[-1]:
        simp.append(path[-1])

    return simp


# =========================================================
# 十一、路径点生成与打印
# =========================================================

def make_output_waypoints(display_start, bfs_start, goal, raw_path):
    """
    生成最终用于后续 STM32 / 电机控制的路径点坐标。

    输出格式：
    [
        ("START_OUT", x, y),
        ("START_IN", x, y),
        ("P", index, x, y),
        ...
        ("END", x, y)
    ]

    说明：
    START_OUT：外围开口外侧点，对应题目要求的“光斑移至外围开口处静止 2 秒”
    START_IN ：进入迷宫白色通道后的第一个安全点
    P        ：沿迷宫白色通道的中间路径点
    END      ：中心终点
    """
    points = []

    if display_start is not None:
        points.append(("START_OUT", display_start[0], display_start[1]))

    if bfs_start is not None:
        points.append(("START_IN", bfs_start[0], bfs_start[1]))

    if raw_path is not None and len(raw_path) > 0:
        p_index = 0

        for i in range(0, len(raw_path), WAYPOINT_STEP):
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


def print_output_waypoints(cx, cy, R, waypoints):
    """
    在终端打印最终路径点。
    后续要发给 STM32 时，就按这个格式发送。
    """
    print("========== OUTPUT WAYPOINTS ==========")
    print("PATH_POINTS_BEGIN")
    print("IMG,%d,%d" % (IMG_W, IMG_H))
    print("CENTER,%d,%d,%d" % (cx, cy, R))

    for item in waypoints:
        if item[0] == "START_OUT":
            _, x, y = item
            print("START_OUT,%d,%d" % (x, y))

        elif item[0] == "START_IN":
            _, x, y = item
            print("START_IN,%d,%d" % (x, y))

        elif item[0] == "P":
            _, index, x, y = item
            print("P,%d,%d,%d" % (index, x, y))

        elif item[0] == "END":
            _, x, y = item
            print("END,%d,%d" % (x, y))

    print("PATH_POINTS_END")
    print("TOTAL_POINTS,%d" % len(waypoints))
    print("======================================")


def draw_output_waypoints(img, waypoints):
    """
    在图像上额外画出最终输出的路径点。
    黄色小点表示真正输出给后续控制系统的路径点。
    """
    if not DRAW_WAYPOINTS:
        return img

    for item in waypoints:
        if item[0] == "P":
            _, index, x, y = item

            try:
                img.draw_circle(x, y, 2, YELLOW, thickness=-1)

                if index % 10 == 0:
                    img.draw_string(x + 3, y - 3, str(index), YELLOW, scale=1)

            except Exception:
                pass

    return img


# =========================================================
# 十二、整体求解：优先安全路径，失败后自动降低安全边界
# =========================================================

def solve_maze(black_mask, cx, cy, R):
    """
    尝试不同 safe_margin。

    先尝试更大的安全边界，让路径尽量走在白色通道中间；
    如果通道被挤断找不到路径，再自动降低安全边界。
    """
    roi_shrink = adaptive_roi_shrink(R)
    base_margin = adaptive_safe_margin(R)

    margins = []

    for m in [base_margin + 1, base_margin, base_margin - 1, 1, 0]:
        if m < 0:
            continue
        if m not in margins:
            margins.append(m)

    print("margin try list:", margins)

    for safe_margin in margins:
        print("try safe_margin:", safe_margin)

        safe_white, danger = build_safe_white(black_mask, cx, cy, R, safe_margin, roi_shrink)

        display_start, bfs_start = find_start_from_gap(safe_white, black_mask, cx, cy, R)

        if display_start is None or bfs_start is None:
            print("start failed with margin:", safe_margin)
            continue

        goal = find_goal_component(safe_white, cx, cy, R)

        if goal is None:
            print("goal failed with margin:", safe_margin)
            continue

        path = bfs_path(safe_white, bfs_start, goal)

        if path is None:
            print("path failed with margin:", safe_margin)
            continue

        simp = simplify_path(path)

        return display_start, bfs_start, goal, path, simp, safe_margin, roi_shrink

    return None


# =========================================================
# 十三、显示与调试
# =========================================================

def show_error(img, disp, msg):
    print("ERROR:", msg)

    try:
        img.draw_rect(0, 0, IMG_W, 36, BLACK, thickness=-1)
        img.draw_string(8, 8, msg, RED, scale=1)
    except Exception as e:
        print("draw error failed:", e)

    disp.show(img)


def draw_result(img, cx, cy, R, display_start, bfs_start, goal, raw_path, simp_path, safe_margin, roi_shrink):
    try:
        img.draw_circle(cx, cy, R, YELLOW, thickness=1)
        img.draw_circle(cx, cy, R - roi_shrink, CYAN, thickness=1)
        img.draw_cross(cx, cy, YELLOW, size=6, thickness=1)
    except Exception:
        pass

    # 画真实 BFS 路径，避免简化路径看起来穿墙
    if raw_path is not None and len(raw_path) >= 2:
        step = 2
        for i in range(0, len(raw_path) - 1, step):
            x1, y1 = raw_path[i]
            x2, y2 = raw_path[i + 1]

            try:
                img.draw_line(x1, y1, x2, y2, BLUE, thickness=2)
            except Exception:
                img.draw_circle(x1, y1, 1, BLUE, thickness=-1)

    # 从显示起点到 BFS 起点画一小段绿线，表示入口方向
    if display_start is not None and bfs_start is not None:
        try:
            img.draw_line(display_start[0], display_start[1], bfs_start[0], bfs_start[1], GREEN, thickness=2)
        except Exception:
            pass

    if display_start is not None:
        img.draw_circle(display_start[0], display_start[1], 5, GREEN, thickness=-1)
        img.draw_string(display_start[0] + 6, display_start[1] - 6, "S", GREEN, scale=1)

    if bfs_start is not None:
        img.draw_circle(bfs_start[0], bfs_start[1], 3, CYAN, thickness=-1)

    if goal is not None:
        img.draw_circle(goal[0], goal[1], 5, RED, thickness=-1)
        img.draw_string(goal[0] + 6, goal[1] - 6, "G", RED, scale=1)

    p_len = len(simp_path) if simp_path else 0

    info1 = "C:%d,%d R:%d" % (cx, cy, R)
    info2 = "P:%d SM:%d RS:%d" % (p_len, safe_margin, roi_shrink)

    try:
        img.draw_rect(0, 0, 220, 36, BLACK, thickness=-1)
        img.draw_string(4, 4, info1, WHITE, scale=1)
        img.draw_string(4, 18, info2, WHITE, scale=1)
    except Exception as e:
        print("draw info failed:", e)

    return img


def print_path_for_debug(display_start, bfs_start, goal, raw_path, simp_path):
    print("========== MAZE RESULT ==========")
    print("DISPLAY_START:", display_start)
    print("BFS_START:", bfs_start)
    print("GOAL:", goal)
    print("RAW_PATH_LEN:", len(raw_path) if raw_path else 0)
    print("SIMPLE_PATH_LEN:", len(simp_path) if simp_path else 0)

    if simp_path:
        print("START,%d,%d" % (simp_path[0][0], simp_path[0][1]))
        for p in simp_path[1:-1]:
            print("P,%d,%d" % (p[0], p[1]))
        print("END,%d,%d" % (simp_path[-1][0], simp_path[-1][1]))

    print("=================================")


# =========================================================
# 十四、主程序
# =========================================================

def main():
    cam, disp = init_camera_display()

    img = preview_and_capture(cam, disp)

    if img is None:
        print("capture failed")
        return

    black_mask = build_black_mask(img)

    if black_mask is None:
        show_error(img, disp, "GRAY FAIL")
        return

    black_mask = clean_black_mask(black_mask)
    black_mask = filter_black_components(black_mask)

    circle = estimate_maze_circle(black_mask)

    if circle is None:
        show_error(img, disp, "NO MAZE")
        return

    cx, cy, R = circle

    result = solve_maze(black_mask, cx, cy, R)

    if result is None:
        show_error(img, disp, "NO PATH")
        return

    display_start, bfs_start, goal, raw_path, simp_path, safe_margin, roi_shrink = result

    # 生成最终路径点坐标
    waypoints = make_output_waypoints(display_start, bfs_start, goal, raw_path)

    # 打印原有调试信息
    print_path_for_debug(display_start, bfs_start, goal, raw_path, simp_path)

    # 打印最终路径点坐标表
    print_output_waypoints(cx, cy, R, waypoints)

    result_img = draw_result(
        img,
        cx,
        cy,
        R,
        display_start,
        bfs_start,
        goal,
        raw_path,
        simp_path,
        safe_margin,
        roi_shrink
    )

    # 在图像上额外画出最终输出的路径点
    result_img = draw_output_waypoints(result_img, waypoints)

    disp.show(result_img)

    while not app.need_exit():
        disp.show(result_img)
        sleep_ms(200)


if __name__ == "__main__":
    main()