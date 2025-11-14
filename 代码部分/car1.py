from maix import image, camera, display, uart, time, gpio, pinmap, err, app, nn
import re
import os

# ============================================================
#                全局变量与系统配置区域
# ============================================================

# ----------【LAB 参数文件路径】----------
PARAM_FILE = "/root/lab_params.txt"

# ----------【功能模式与标志位】----------
function = 999                  # 功能模式：0=回退模式，1=正常运行，999=初始化状态（防止误运行）
Stop_flag = False                # 停止标志：True 表示暂停所有行为（紧急停止或任务结束）
Show_img_flag = False            # 是否显示图像：True 时在屏幕上显示识别画面（可能影响帧率）
Target_flag = False              # 目标标志：是否已经确认目标数字（例如确定目标为数字5）
Last_line_flag = False           # 上一帧是否检测到线路（用于判断丢线或保持方向）
Last_Crossing_flag = False       # 上一帧是否检测到十字路口（防止重复检测十字）
Last_Crossing_flag_nums = False  # 上一次十字检测时是否有数字参与（用于避免重复触发识别逻辑）
Is_all_Init_flag = False         # 系统是否完成初始化（相机、模型、通信等）

base_state = 0                   # 主状态机当前状态：1巡线 / 2准备识别 / 3数字识别 / 4执行动作等
base_state_3_seen_once = False   # 状态3：是否曾经检测到目标数字（用于稳定识别的记忆变量）
cross_count = 0                  # 十字路口计数器：记录经过了几个十字路
send_count = 0                   # 发送计数器：统计向下位机发送指令的次数
base_state_3_send_flag = False   # 状态3：是否已经发送过识别结果（防止重复发送）
base_state_3_count = 0           # 状态3：总帧计数（用于计算检测稳定性）
base_state_3_first = False       # 状态3：是否为第一次检测到目标数字
base_state_3_correct_count = 0   # 状态3：累计检测到正确目标的帧数（用于置信判断）
turn_pending = False             # 是否有待执行的转向命令（检测到但尚未执行）
pending_direction = None         # 待执行的转向方向（'LEFT' / 'RIGHT' / 'STRAIGHT'）

Line_blob_x = None

turn_flag = True

# ----------【日志系统】----------
log_idx = -1                      # 当前日志索引
log = []                         # 十字记录日志：0直行 1左转 2右转

# ----------【数字识别计数系统】----------
candidate_num = None             # 当前候选数字
confirmed_num = None             # 确认后的目标数字
count_candidate = 0              # 候选数字累计次数
CONFIRM_THRESHOLD = 20           # 达到此次数后确认数字

# ----------【串口命令定义】----------
LEFT = 200                       # 左转命令
RIGHT = 250                      # 右转命令
STRAIGHT = 1000
STOP = 2000                      # 停止命令
OK = 3000                        # 数字识别完成信号
straighten_the_steering_wheel = 300

# ----------【颜色阈值 LAB】----------
lab = {
    "Lmin": 16, "Lmax": 36,
    "Amin": 34, "Amax": 55,
    "Bmin": 20, "Bmax": 40
}
thresholds = [[lab["Lmin"], lab["Lmax"], lab["Amin"], lab["Amax"], lab["Bmin"], lab["Bmax"]]]

# ----------【ROI 区域设置】----------
Crossing_Red_rois_row = [10, 83, 300, 40]   # 优先检测区域
Crossing_Red_rois_column = [40, 210, 240, 40]
Line_Red_rois = [10, 163, 300, 45]      # 线路检测区域

# ----------【菜单与触摸屏参数】----------
show_binary = False              # 是否显示二值化图像
last_Target_flag = False
# ============================================================
#                设备初始化区域
# ============================================================

# ----------【YOLO 模型初始化】----------
detector = nn.YOLOv5(model="/root/models/find_numbers/model_239336.mud", dual_buff=True)

# ----------【摄像头与显示屏初始化】----------
cam = camera.Camera(detector.input_width(), detector.input_height(), detector.input_format())
disp = display.Display()
cam.skip_frames(30)  # 跳过前30帧以稳定图像

# ----------【GPIO 初始化】----------
pin_name = "B3"
gpio_name = "GPIOB3"
err.check_raise(pinmap.set_pin_function(pin_name, gpio_name), "set pin failed")
led = gpio.GPIO(gpio_name, gpio.Mode.OUT)
led.value(0)  # 初始关闭 LED

# ----------【串口初始化】----------
devices = uart.list_devices()
serial = uart.UART(devices[0], 115200)

def Show_base_state():
    # 只在 base_state 更新后调用，用于显示一次当前状态
    img = image.Image(320, 320)
    img.draw_string(50, 50, "base_state:", image.COLOR_WHITE, scale=2, thickness=2)
    img.draw_string(125, 80, str(base_state), image.COLOR_WHITE, scale=3, thickness=3)
    disp.show(img)

Show_base_state()

def Is_all_Init():
    global function, Stop_flag, Show_img_flag, Target_flag, Last_line_flag
    global Last_Crossing_flag, Is_all_Init_flag
    global log_idx, log
    global candidate_num, confirmed_num, count_candidate
    global current_menu, show_binary, last_pressed, last_Target_flag, Last_Crossing_flag_nums
    global base_state_3_seen_once,cross_count,base_state_3_send_flag,base_state_3_count
    global base_state_3_correct_count,base_state_3_first, send_count
    global turn_pending,pending_direction
    global base_state
    global turn_flag

    if Is_all_Init_flag:
        # ----------【功能模式与标志位初始化】----------
        function = 999
        Stop_flag = False
        Show_img_flag = False
        Target_flag = False
        Last_line_flag = False
        Last_Crossing_flag = False
        Last_Crossing_flag_nums = False
        Is_all_Init_flag = False   # 自身标志重置
        base_state_3_seen_once = False   # 曾经是否看到目标（记忆变量）
        cross_count = 0
        base_state_3_send_flag = False
        base_state_3_count = 0
        base_state_3_first = False
        base_state_3_correct_count = 0
        send_count = 0
        turn_pending = False       # 是否有待执行的转向
        pending_direction = None  # 待执行的方向

        turn_flag = True

        # ----------【状态循环逻辑】----------
        if base_state == 0:
            base_state = 1
        else:
            base_state = (base_state % 5) + 1

        Show_base_state()

        print(f"base_state 更新为: {base_state}")

        # ----------【日志系统初始化】----------
        log_idx = -1
        log = []

        # ----------【数字识别计数系统初始化】----------
        candidate_num = None
        confirmed_num = None
        count_candidate = 0

        # ----------【菜单与触摸屏参数初始化】----------
        current_menu = "setting"
        show_binary = False
        last_Target_flag = False

        print(">>> 系统变量已全部初始化完毕 <<<")

# ============================================================
#                串口通信相关
# ============================================================

# -----------------------------
# 串口接收回调函数
# -----------------------------
def on_received(serial: uart.UART, data: bytes):
    """
    - 当串口接收到数据时触发
    - 匹配格式 $数字*
      $20* → 停止
      $30* → 取消停止
      $0* / $1* → 切换功能模式
    """
    global function, Stop_flag, Is_all_Init_flag,base_state_3_send_flag,base_state_3_first, turn_flag
    text = data.decode('utf-8', errors='ignore')
    print("received:", data)
    m = re.match(r'\$(\d+)\*', text)
    if m:
        order = int(m.group(1))
        if order == 20:
            Stop_flag = True
        elif order == 30:
            Stop_flag = False
        elif order == 0 or order == 1 or order == 2:
            function = order
        elif order == 10:
            Is_all_Init_flag = True
        elif order == 400:
            base_state_3_send_flag = True
        elif order == 50:
            base_state_3_first = True
        elif order == 60:
            turn_flag = True

serial.set_received_callback(on_received)  # 注册串口回调函数

# -----------------------------
# 串口发送函数
# -----------------------------
def Send_Data(content):
    """
    - 串口发送封装
    - 发送格式: $内容*
    """
    packet = f"${content}*"
    serial.write(packet.encode("ascii"))
    # print("发送：", packet)

# ============================================================
#                图像处理与识别区域
# ============================================================

# -----------------------------
# 十字检测函数（优先区域）
# -----------------------------
def Is_Crossing(img):
    """
    - 在优先 ROI 中查找红色 blob
    - 当 blob 宽度大于阈值时返回 True
    """
    flag = [False,False]
    img.draw_rect(Crossing_Red_rois_row[0], Crossing_Red_rois_row[1],
                  Crossing_Red_rois_row[2], Crossing_Red_rois_row[3], image.COLOR_YELLOW)
    img.draw_rect(Crossing_Red_rois_column[0], Crossing_Red_rois_column[1],
                  Crossing_Red_rois_column[2], Crossing_Red_rois_column[3], image.COLOR_YELLOW)
    blobs = img.find_blobs(thresholds, roi=Crossing_Red_rois_row, pixels_threshold=10,merge=True,margin=500)
    if blobs:
        largest_blob = 0
        largest_i = 0
        for i in range(len(blobs)):
            if blobs[i].area() >= largest_blob:
                largest_blob = blobs[i].area()
                largest_i = i
        img.draw_rect(blobs[largest_i].x(), blobs[largest_i].y(),
                      blobs[largest_i].w(), blobs[largest_i].h(), image.COLOR_GREEN)
        if blobs[largest_i].w() > 130 and blobs[largest_i].h() > 10:
            flag[0] = True
    
    blobs = img.find_blobs(thresholds, roi=Crossing_Red_rois_column, pixels_threshold=500)
    if blobs:
        flag[1]=True
    
    if flag[0] and flag[1]:
        return True

    return False

# -----------------------------
# 线路追踪函数
# -----------------------------
def Line_track(img):
    """
    - 在线路 ROI 内检测红色 blob
    - 计算偏移误差，发送左右控制信号
    - 如果检测不到并 Stop_flag=True，则发送 STOP
    """
    global Stop_flag,Line_blob_x
    img.draw_rect(Line_Red_rois[0], Line_Red_rois[1],
                  Line_Red_rois[2], Line_Red_rois[3], image.COLOR_BLUE)
    blobs = img.find_blobs(thresholds, roi=Line_Red_rois, pixels_threshold=10,merge=True,margin=500)
    if blobs:
        largest_blob = 0
        largest_i = 0
        for i in range(len(blobs)):
            if blobs[i].area() >= largest_blob:
                largest_blob = blobs[i].area()
                largest_i = i
        img.draw_rect(blobs[largest_i].x(), blobs[largest_i].y(),
                      blobs[largest_i].w(), blobs[largest_i].h(), image.COLOR_GREEN,thickness= 2)
        error = blobs[largest_i].cx() - img.width() // 2
        Line_blob_x = blobs[largest_i].cx()
        Send_Data(error)
    elif Stop_flag:
        Send_Data(STOP)
        Stop_flag = False

# -----------------------------
# 数字识别函数
# -----------------------------
def Find_nums(img):
    """
    功能说明：
    使用 YOLO 模型检测画面中的数字目标，根据不同运行状态（base_state）
    执行相应的决策逻辑。该函数既处理“数字确认阶段”，也处理“已确认目标阶段”。
    无论检测到与否，都会返回一个方向指令（LEFT / RIGHT / STRAIGHT）。

    参数：
        img : 当前帧图像

    返回：
        一个方向命令（LEFT / RIGHT / STRAIGHT）
    """

    # -----------------------------
    # 全局变量声明
    # -----------------------------
    global Target_flag, candidate_num, count_candidate, CONFIRM_THRESHOLD, confirmed_num, function
    global base_state, base_state_3_seen_once
    global cross_count, Last_Crossing_flag_nums, send_count, base_state_3_send_flag
    global base_state_3_count, base_state_3_first, base_state_3_correct_count
    global turn_pending, pending_direction
    global Line_blob_x

    # ============================================================
    #                   1. YOLO 检测数字目标
    # ============================================================
    objs = detector.detect(img, conf_th=0.75, iou_th=0.25)

    # -----------------------------
    # 筛选检测结果：
    #   - 仅保留图像下方的目标（y > 30）
    #   - 若检测到多个目标，仅保留最靠左的两个
    # -----------------------------
    if len(objs) >= 2:
        if all(obj.y > 30 for obj in objs):   # 所有目标都在下方
            objs = sorted(objs, key=lambda o: o.x)[:2]
        else:
            objs = []
    elif len(objs) == 1:
        if objs[0].y > 30:
            objs = [objs[0]]
        else:
            objs = []
    else:
        objs = []

    # ============================================================
    #                   2. 已确认目标阶段
    # ============================================================
    if Target_flag and function == 1:
        # 绘制检测框与标签
        for obj in objs:
            img.draw_rect(obj.x, obj.y, obj.w, obj.h, color=image.COLOR_BLUE)
            msg = f'{detector.labels[obj.class_id]}: {obj.score:.2f}'
            img.draw_string(obj.x, obj.y, msg, color=image.COLOR_BLUE)

        # ---------- 状态1：根据数字内容直接决定方向 ----------
        # 数字1 → 左转；数字2 → 右转
        if base_state == 1:
            if confirmed_num == "1":
                pending_direction = LEFT
                turn_pending = True
                return LEFT
            elif confirmed_num == "2":
                pending_direction = RIGHT
                turn_pending = True
                return RIGHT

        # ---------- 状态2、4：根据数字在画面中的位置决定方向 ----------
        elif base_state == 2 or base_state == 4:
            for obj in objs:
                if confirmed_num == detector.labels[obj.class_id]:
                    center_x = obj.x + obj.w // 2
                    print("目标中心:", center_x, "图像中心:", img.width() // 2)
                    if center_x >= img.width() // 2:
                        pending_direction = RIGHT
                        turn_pending = True
                        return RIGHT
                    else:
                        pending_direction = LEFT
                        turn_pending = True
                        return LEFT

        # ---------- 状态3、5：数字稳定检测与十字计数阶段 ----------
        elif base_state == 3 or base_state == 5:
            saw_digit = False          # 本帧是否看到数字
            correct_detected = False   # 本帧是否看到正确数字

            # 遍历检测到的所有目标
            for obj in objs:
                if confirmed_num == detector.labels[obj.class_id]:
                    correct_detected = True
                saw_digit = True

            # 连续检测稳定化机制：连续5帧检测到目标，才算“看过一次”
            if correct_detected:
                base_state_3_correct_count += 1
            else:
                base_state_3_correct_count = 0

            if base_state_3_correct_count >= 5:
                base_state_3_seen_once = True

            # ---------- 十字路口检测与计数 ----------
            if Is_Crossing(img):
                if not Last_Crossing_flag_nums:
                    cross_count += 1
                    print(f"检测到第 {cross_count} 个十字")
                    Last_Crossing_flag_nums = True
            else:
                Last_Crossing_flag_nums = False

            # ---------- 前两个十字：始终直行 ----------
            if cross_count <= 2:
                return STRAIGHT

            # ---------- 第二个十字后回正 ----------
            if cross_count >= 2 and base_state_3_send_flag and saw_digit:
                if send_count == 0:
                    Send_Data(straighten_the_steering_wheel)
                    print("检测到数字 → 回正")
                    send_count = 1

            # ---------- 到达第三个十字后决定最终转向 ----------
            if base_state_3_count == 0:
                if base_state_3_seen_once and Is_Crossing(img) and cross_count >= 3:
                    print("状态3检测到过目标 → LEFT")
                    pending_direction = LEFT
                    turn_pending = True
                    base_state_3_count += 1
                    return LEFT
                elif Is_Crossing(img) and cross_count >= 3:
                    print("状态3未检测到目标 → RIGHT")
                    pending_direction = RIGHT
                    turn_pending = True
                    base_state_3_count += 1
                    return RIGHT

            # ---------- 状态3初次阶段：对数字位置进行微调 ----------
            if base_state_3_first:
                for obj in objs:
                    if confirmed_num == detector.labels[obj.class_id]:
                        center_x = obj.x + obj.w // 2
                        if center_x >= Line_blob_x :
                            pending_direction = RIGHT
                            turn_pending = True
                            return RIGHT
                        elif center_x <= Line_blob_x:
                            pending_direction = LEFT
                            turn_pending = True
                            return LEFT

    # ============================================================
    #                   3. 未确认目标阶段（候选检测）
    # ============================================================
    if not Target_flag:
        # 仅当检测到一个数字时，才作为候选
        if len(objs) == 1:
            current_num = detector.labels[objs[0].class_id]

            # 与上一帧一致则累计计数，否则重置
            if candidate_num == current_num:
                count_candidate += 1
            else:
                candidate_num = current_num
                count_candidate = 1

            # 连续检测达到阈值则确认数字
            if count_candidate >= CONFIRM_THRESHOLD:
                confirmed_num = candidate_num
                Target_flag = True
                Send_Data(OK)
                print(f"确认目标数字: {confirmed_num}")

        # 未检测到或检测结果不稳定时，重置候选状态
        else:
            candidate_num = None
            count_candidate = 0



# -----------------------------
# 十字路口转向控制函数
# -----------------------------
def Turn(img, direction):
    """
    - 根据当前功能模式与方向值控制转弯逻辑
    - function=1：记录路径
    - function=0：回退路径
    """
    global log_idx, log, function, Last_Crossing_flag,turn_pending,turn_flag
    if Is_Crossing(img) and turn_flag:
        if function == 1:
            if direction == LEFT:
                Send_Data(LEFT)
                turn_flag = False
                turn_pending = False
                print("LEFT")
                if not Last_Crossing_flag:
                    log_idx += 1
                    log.append(1)
                    print(f"log: {log}, log_idx: {log_idx:.02f}")
                    Last_Crossing_flag = True
            elif direction == RIGHT:
                Send_Data(RIGHT)
                turn_flag = False
                turn_pending = False
                print("RIGHT")
                if not Last_Crossing_flag:
                    log_idx += 1
                    log.append(2)
                    print(f"log: {log}, log_idx: {log_idx:.02f}")
                    Last_Crossing_flag = True
            elif direction == STRAIGHT:
                Send_Data(STRAIGHT)
                turn_flag = False
                print("STRAIGHT")
                if not Last_Crossing_flag:
                    log_idx += 1
                    log.append(0)
                    print(f"log: {log}, log_idx: {log_idx:.02f}")
                    Last_Crossing_flag = True

        elif function == 0:
            if log_idx >= 0 and log_idx < len(log):
                if log[log_idx] == 1:
                    Send_Data(RIGHT)
                    turn_flag = False
                    print("RIGHT")
                elif log[log_idx] == 2:
                    Send_Data(LEFT)
                    turn_flag = False
                    print("LEFT")

            if not Last_Crossing_flag:
                if log_idx >= 0:
                    log_idx -= 1
                    log.pop()
                    print(f"log: {log}, log_idx: {log_idx:.02f}")
                Last_Crossing_flag = True
    else:
        Last_Crossing_flag = False

# ============================================================
#                菜单与触摸控制区域
# ============================================================
def Show_found_num():
    global last_Target_flag
    if Target_flag and not last_Target_flag:
        img = image.Image(320, 320)
        img.draw_rect(0,0,320,320,image.COLOR_BLACK,-1)
        match confirmed_num:
            case "1":
                img.draw_string(160, 160, "1", image.COLOR_WHITE,scale=6,thickness=5)
            case "2":
                img.draw_string(160, 160, "2", image.COLOR_WHITE,scale=6,thickness=5)
            case "3":
                img.draw_string(160, 160, "3", image.COLOR_WHITE,scale=6,thickness=5)
            case "4":
                img.draw_string(160, 160, "4", image.COLOR_WHITE,scale=6,thickness=5)
            case "5":
                img.draw_string(160, 160, "5", image.COLOR_WHITE,scale=6,thickness=5)
            case "6":
                img.draw_string(160, 160, "6", image.COLOR_WHITE,scale=6,thickness=5)
            case "7":
                img.draw_string(160, 160, "7", image.COLOR_WHITE,scale=6,thickness=5)
            case "8":
                img.draw_string(160, 160, "8", image.COLOR_WHITE,scale=6,thickness=5)
            case _:
                img.draw_string(160, 160, "0", image.COLOR_WHITE,scale=6,thickness=5)
        disp.show(img)
    last_Target_flag = Target_flag


# ----------【读取参数函数】----------
def load_lab_params():
    global thresholds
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
        thresholds = [[lab["Lmin"], lab["Lmax"], lab["Amin"], lab["Amax"], lab["Bmin"], lab["Bmax"]]]
        print("[INFO] 参数已从文件读取:", lab)
    except Exception as e:
        print("[ERROR] 读取失败:", e)

    

# ============================================================
#                主循环
# ============================================================
load_lab_params()
while not app.need_exit():
    img = cam.read()

    direction = Find_nums(img)
    if not Is_Crossing(img):
        Line_track(img)
    if turn_pending:
        Turn(img, pending_direction)
    else:
        Turn(img, direction)

    Is_all_Init()
    Show_found_num()
    # fps = time.fps()
    # print(f"time: {1000/fps:.02f}ms, fps: {fps:.02f}")
    # disp.show(img)
