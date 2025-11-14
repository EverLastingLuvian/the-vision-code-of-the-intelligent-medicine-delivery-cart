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
Target_flag = False              # 目标标志：是否已经确认目标数字（例如确定目标为数字5）

Is_all_Init_flag = False         # 系统是否完成初始化（相机、模型、通信等）

expand_state = -1                

turn_pending = False             # 是否有待执行的转向命令（检测到但尚未执行）
pending_direction = None         # 待执行的转向方向（'LEFT' / 'RIGHT' / 'STRAIGHT'）

cross_count = 0                  # 全局十字计数（所有状态共享）
Last_Crossing_flag_nums = False  # 十字去抖标志（上一帧是否为十字）
state2_turned_count = 0          # 记录在状态2下已经触发过几次转向（第2个、第3个）
state2_send_count = 0            # 如需向舵机/底盘发送一次性命令可用（保底）

expand_state_3_send_flag = False
expand_state_3_correct_count = 0
expand_state_3_seen_once = False
expand_state_3_first = False
send_count = 0 
expand_state_3_count = 0

Line_blob_x = None

turn_flag = True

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
current_menu = "setting"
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


def Show_expand_state():
    # 只在 expand_state 更新后调用，用于显示一次当前状态
    img = image.Image(320, 320)
    img.draw_rect(0, 0, 320, 320, image.COLOR_BLACK, -1)
    img.draw_string(50, 50, "expand_state:", image.COLOR_WHITE, scale=2, thickness=2)
    img.draw_string(125, 80, str(expand_state), image.COLOR_WHITE, scale=3, thickness=3)
    disp.show(img)

Show_expand_state()

def Is_all_Init():
    global function, Stop_flag, Target_flag
    global  Is_all_Init_flag
    global candidate_num, confirmed_num, count_candidate
    global current_menu, show_binary
    global turn_pending,pending_direction
    global expand_state
    global cross_count, Last_Crossing_flag_nums, state2_turned_count, state2_send_count
    global pending_direction, turn_pending
    global expand_state_3_send_flag, expand_state_3_correct_count, expand_state_3_seen_once, expand_state_3_first
    global send_count, expand_state_3_count
    global turn_flag

    if Is_all_Init_flag:
        # ----------【功能模式与标志位初始化】----------
        function = 999
        Stop_flag = False
        Target_flag = False

        Is_all_Init_flag = False   # 自身标志重置

        turn_pending = False       # 是否有待执行的转向
        pending_direction = None  # 待执行的方向

        cross_count = 0                  # 全局十字计数（所有状态共享）
        Last_Crossing_flag_nums = False  # 十字去抖标志（上一帧是否为十字）
        state2_turned_count = 0          # 记录在状态2下已经触发过几次转向（第2个、第3个）
        state2_send_count = 0            # 如需向舵机/底盘发送一次性命令可用（保底）

        expand_state_3_send_flag = False
        expand_state_3_correct_count = 0
        expand_state_3_seen_once = False
        expand_state_3_first = False

        send_count = 0 
        expand_state_3_count = 0

        turn_flag = True


       # ----------【状态循环逻辑】----------
        expand_state = (expand_state + 1) % 3
        Show_expand_state()


        print(f"expand_state 更新为: {expand_state}")
        # ----------【数字识别计数系统初始化】----------
        candidate_num = None
        confirmed_num = None
        count_candidate = 0

        # ----------【菜单与触摸屏参数初始化】----------
        current_menu = "setting"
        show_binary = False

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
    global function, Stop_flag, Is_all_Init_flag,turn_flag
    text = data.decode('utf-8', errors='ignore')
    print("received:", data)
    m = re.match(r'\$(\d+)\*', text)
    if m:
        order = int(m.group(1))
        if order == 20:
            Stop_flag = True
        elif order == 30:
            Stop_flag = False
        elif order == 0 or order == 1:
            function = order
        elif order == 10:
            Is_all_Init_flag = True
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
        if blobs[largest_i].w() > 80 and blobs[largest_i].h() > 10:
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
        使用 YOLO 模型检测图像中的数字目标，并根据当前运行状态（expand_state）
        执行不同的逻辑决策。函数会在“目标未确认阶段”与“目标已确认阶段”之间切换。
        始终返回一个方向控制命令（LEFT / RIGHT / STRAIGHT）。

    参数：
        img : 当前帧图像对象

    返回：
        方向命令（LEFT / RIGHT / STRAIGHT）
    """

    # -----------------------------
    # 全局变量声明（仅保留实际使用的）
    # -----------------------------
    global Target_flag, candidate_num, count_candidate, CONFIRM_THRESHOLD, confirmed_num
    global function, expand_state
    global Line_blob_x
    # ============================================================
    # 1. YOLO 数字检测阶段
    # ============================================================
    objs = detector.detect(img, conf_th=0.75, iou_th=0.25)

    # -----------------------------
    # 检测结果筛选：
    #   - 仅保留 y > 30 的下部目标（避免误检上部背景）
    #   - 若检测到多个目标，仅保留最靠左的两个
    # -----------------------------
    if len(objs) >= 2:
        if all(obj.y > 30 for obj in objs):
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
    # 2. 已确认目标阶段（Target_flag == True）
    # ============================================================
    if Target_flag and function == 1:
        # 绘制检测框与识别标签
        for obj in objs:
            img.draw_rect(obj.x, obj.y, obj.w, obj.h, color=image.COLOR_RED)
            msg = f'{detector.labels[obj.class_id]}: {obj.score:.2f}'
            img.draw_string(obj.x, obj.y, msg, color=image.COLOR_RED)

        # ---------- 状态 1：根据数字位置进行方向调整 ----------
        if expand_state == 1:
            for obj in objs:
                if confirmed_num == detector.labels[obj.class_id]:
                    center_x = obj.x + obj.w // 2
                    print("目标中心:", center_x, "图像中心:", img.width() // 2)
                    if center_x >= img.width() // 2:
                        return LEFT
                    else:
                        return RIGHT
        
            # ---------- 状态2：第2个十字左转， 第3个十字再左转 ----------
        if expand_state == 2:
            # 需要访问并修改这些全局计数/标志
            global cross_count, Last_Crossing_flag_nums, state2_turned_count, state2_send_count
            global pending_direction, turn_pending
            global expand_state_3_send_flag, expand_state_3_correct_count, expand_state_3_seen_once, expand_state_3_first
            global send_count, expand_state_3_count

            saw_digit = False          # 本帧是否看到数字
            correct_detected = False   # 本帧是否看到正确数字

            # 遍历检测到的所有目标
            for obj in objs:
                if confirmed_num == detector.labels[obj.class_id]:
                    correct_detected = True
                saw_digit = True

            # 连续检测稳定化机制：连续5帧检测到目标，才算“看过一次”
            if correct_detected:
                expand_state_3_correct_count += 1
            else:
                expand_state_3_correct_count = 0

            if expand_state_3_correct_count >= 5:
                expand_state_3_seen_once = True

            # 更新十字去抖与计数
            if Is_Crossing(img):
                if not Last_Crossing_flag_nums:
                    cross_count += 1
                    print(f"[状态2] 检测到第 {cross_count} 个十字")
                    Last_Crossing_flag_nums = True
            else:
                Last_Crossing_flag_nums = False

            # 如果到达第2个十字并且还没在第2上转（防止重复触发）
            if cross_count == 2 and state2_turned_count < 1:
                pending_direction = LEFT
                turn_pending = True
                state2_turned_count += 1
                print("[状态2] 在第2个十字执行 LEFT")
                return LEFT

            # 到达第3个十字并且第3次转向还没触发
            if cross_count == 3 and state2_turned_count < 2:
                pending_direction = LEFT
                turn_pending = True
                state2_turned_count += 1
                print("[状态2] 在第3个十字执行 LEFT")
                return LEFT

            if cross_count >= 4 and expand_state_3_send_flag and saw_digit:
                if send_count == 0:
                    Send_Data(straighten_the_steering_wheel)
                    print("检测到数字 → 回正")
                    send_count = 1

            # ---------- 到达第三个十字后决定最终转向 ----------
            if expand_state_3_count == 0:
                if expand_state_3_seen_once and Is_Crossing(img) and cross_count >= 3:
                    print("状态3检测到过目标 → LEFT")
                    pending_direction = LEFT
                    turn_pending = True
                    expand_state_3_count += 1
                    return LEFT
                elif Is_Crossing(img) and cross_count >= 3:
                    print("状态3未检测到目标 → RIGHT")
                    pending_direction = RIGHT
                    turn_pending = True
                    expand_state_3_count += 1
                    return RIGHT

            if expand_state_3_first:
                for obj in objs:
                    if confirmed_num == detector.labels[obj.class_id]:
                        center_x = obj.x + obj.w // 2
                        if center_x >= img.width() // 2:
                            pending_direction = RIGHT
                            turn_pending = True
                            return RIGHT
                        else:
                            pending_direction = LEFT
                            turn_pending = True
                            return LEFT

    # ============================================================
    # 3. 未确认目标阶段（Target_flag == False）
    # ============================================================
    if not Target_flag:
        # 若仅检测到一个数字，则作为候选
        if len(objs) == 1:
            current_num = detector.labels[objs[0].class_id]

            # 若连续检测到同一数字则计数，否则重置
            if candidate_num == current_num:
                count_candidate += 1
            else:
                candidate_num = current_num
                count_candidate = 1

            # 当计数达到阈值时确认目标数字
            if count_candidate >= CONFIRM_THRESHOLD:
                confirmed_num = candidate_num
                Target_flag = True
                Send_Data(OK)
                print(f"确认目标数字: {confirmed_num}")

        # 若未检测到或检测不稳定则重置候选状态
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
    global function, turn_pending
    global expand_state
    global turn_flag
    if Is_Crossing(img):
        if function == 1:
            if direction == LEFT:
                Send_Data(LEFT)
                turn_flag = False
                turn_pending = False
                print("LEFT")

            elif direction == RIGHT:
                Send_Data(RIGHT)
                turn_flag = False
                turn_pending = False
                print("RIGHT")

            elif direction == STRAIGHT:
                print("STRAIGHT")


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
