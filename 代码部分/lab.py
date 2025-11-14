from maix import image, camera, display, time, touchscreen, app
import os

# ============================================================
#                全局变量与系统配置区域
# ============================================================

# ----------【功能模式与标志位】----------
Last_line_flag = False           # 上一次是否检测到线路
Last_Crossing_flag = False       # 上一次是否检测到十字

# ----------【LAB 参数文件路径】----------
PARAM_FILE = "/root/lab_params.txt"

# ----------【默认参数】----------
lab = {
    "Lmin": 17, "Lmax": 37,
    "Amin": 35, "Amax": 55,
    "Bmin": 23, "Bmax": 43
    }
# ----------【ROI 区域设置】----------
Crossing_Red_rois = [10, 83, 300, 40]   # 优先检测区域
Line_Red_rois = [10, 163, 300, 45]      # 线路检测区域

# ----------【菜单与触摸屏参数】----------
current_menu = "lab"            # 当前界面
show_binary = False              # 是否显示二值化图像
last_pressed = False             # 上一帧触摸状态
last_Target_flag = False

# ============================================================
#                设备初始化区域
# ============================================================

# ----------【摄像头与显示屏初始化】----------
cam = camera.Camera(320, 320)
disp = display.Display()
cam.skip_frames(30)  # 跳过前30帧以稳定图像
ts = touchscreen.TouchScreen()


# ----------【保存参数函数】----------
def save_lab_params():
    try:
        with open(PARAM_FILE, "w") as f:
            f.write(f"<LAB>\n")
            for k, v in lab.items():
                f.write(f"{k}:{v}\n")
            f.write(f"</LAB>\n")
        print("[INFO] LAB 参数已保存到文件")
    except Exception as e:
        print("[ERROR] 保存失败:", e)

# ----------【读取参数函数】----------
def load_lab_params():
    if not os.path.exists(PARAM_FILE):
        print("[WARN] 未找到参数文件，使用默认参数")
        return
    try:
        with open(PARAM_FILE, "r") as f:
            lines = f.readlines()
        for line in lines:
            if ":" in line:
                k, v = line.strip().split(":")
                if k in lab:
                    lab[k] = int(v)
        print("[INFO] 参数已从文件读取:", lab)
    except Exception as e:
        print("[ERROR] 读取失败:", e)

def draw_buttons(img, buttons):
    """绘制按钮矩形和标签"""
    for label, (x, y, w, h, color) in buttons.items():
        img.draw_rect(x, y, w, h, color=color, thickness=2)
        img.draw_string(x + 5, y + 10, label, color=color, scale=1)

def is_in(x, y, pos):
    """判断点是否在按钮内"""
    bx, by, bw, bh = pos[:4]
    return bx <= x <= bx + bw and by <= y <= by + bh

def menu_lab(img):
    """LAB 调参菜单"""
    buttons = {
        "SAVE": (100, 10, 60, 40, image.COLOR_WHITE),
        "BINARY": (180, 10, 65, 40, image.COLOR_WHITE),
        "Lmin+": (5, 50, 60, 40, image.COLOR_BLUE),
        "Lmin-": (5, 110, 60, 40, image.COLOR_BLUE),
        "Lmax+": (5, 160, 60, 40, image.COLOR_BLUE),
        "Lmax-": (5, 210, 60, 40, image.COLOR_BLUE),
        "Amin+": (260, 50, 60, 40, image.COLOR_GREEN),
        "Amin-": (260, 110, 60, 40, image.COLOR_GREEN),
        "Amax+": (260, 160, 60, 40, image.COLOR_GREEN),
        "Amax-": (260, 210, 60, 40, image.COLOR_GREEN),
        "Bmin+": (30, 280, 60, 40, image.COLOR_RED),
        "Bmin-": (100, 280, 60, 40, image.COLOR_RED),
        "Bmax+": (180, 280, 60, 40, image.COLOR_RED),
        "Bmax-": (250, 280, 60, 40, image.COLOR_RED),
    }
    draw_buttons(img, buttons)
    img.draw_string(110, 100, f"L={lab['Lmin']}~{lab['Lmax']}", image.COLOR_YELLOW, scale=1)
    img.draw_string(110, 140, f"A={lab['Amin']}~{lab['Amax']}", image.COLOR_YELLOW, scale=1)
    img.draw_string(110, 180, f"B={lab['Bmin']}~{lab['Bmax']}", image.COLOR_YELLOW, scale=1)
    return buttons

# ----------【触摸处理函数】----------
def handle_touch(x, y, buttons):
    global current_menu, show_binary
    for label, pos in buttons.items():
        if is_in(x, y, pos):
            if label == "BINARY":
                show_binary = not show_binary
            elif label == "SAVE":
                save_lab_params()
            elif label.endswith("+"):
                lab[label[:-1]] += 1
            elif label.endswith("-"):
                lab[label[:-1]] -= 1
            break

def Menu_Init(img):
    """菜单界面初始化与触摸读取"""
    global last_pressed
    x_touch, y_touch, pressed = ts.read()
    x_img, y_img = image.resize_map_pos_reverse(
        img.width(), img.height(),
        disp.width(), disp.height(),
        image.Fit.FIT_CONTAIN,
        x_touch, y_touch
    )
    
    if show_binary:
        img = img.to_format(image.Format.FMT_GRAYSCALE).binary(
            thresholds=[[lab["Lmin"], lab["Lmax"],
                            lab["Amin"], lab["Amax"],
                            lab["Bmin"], lab["Bmax"]]])

    btns = menu_lab(img)

    if pressed and not last_pressed:
        handle_touch(x_img, y_img, btns)
    last_pressed = pressed

    disp.show(img)

# ============================================================
#                主循环
# ============================================================
load_lab_params()
while not app.need_exit():
    img = cam.read()
    x_touch, y_touch, pressed = ts.read()
    x_img, y_img = image.resize_map_pos_reverse(
        img.width(), img.height(),
        disp.width(), disp.height(),
        image.Fit.FIT_CONTAIN,
        x_touch, y_touch
    )

    if show_binary:
        img = img.to_format(image.Format.FMT_GRAYSCALE).binary(
            thresholds=[[lab["Lmin"], lab["Lmax"],
                            lab["Amin"], lab["Amax"],
                            lab["Bmin"], lab["Bmax"]]])

    btns = menu_lab(img)

    if pressed and not last_pressed:
        handle_touch(x_img, y_img, btns)
    last_pressed = pressed

    disp.show(img)