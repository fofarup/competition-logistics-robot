# STAGE1_：转盘抓取；STAGE2_：粗加工；STAGE3_：精加工。其他参数为共用。
"""new_gc 全流程集中配置。

所有坐标均为下位机协议原值。底盘 move_v 的 X/Y 单位为 mm、Z 为角度；
机械臂 move_a 与夹爪 gripper 的三个字段按电控协议原样发送，不额外缩放。
"""
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]

# ---- 硬件 ----
SERIAL_PORT = "/dev/ttyUSB0"
SERIAL_BAUDRATE = 115200
# 联调阶段打印每次串口TX、RX原始十六进制字节及成功解析的mode。只影响
# 日志，不改变命令内容和时序；确认通信稳定后可改为 False。
SERIAL_TRACE = True
# 下置相机只负责物料/圆环识别；侧边相机只负责二维码，二者通过 USB
# 设备序列号生成的 by-id 路径绑定，不能退回不稳定的 /dev/videoN 编号。
ARM_CAMERA_DEVICE = "/dev/v4l/by-id/usb-DCX-250107-ZW_DECXIN-video-index0"
SCAN_CAMERA_DEVICE = (
    "/dev/v4l/by-id/"
    "usb-HJ_USB_2.0_Camera_HJ_USB_2.0_Camera_SN0001-video-index0"
)
# 兼容原有命令行参数和工具脚本。
CAMERA_DEVICE = ARM_CAMERA_DEVICE
CAMERA_WIDTH = 1280
CAMERA_HEIGHT = 720
# 相机打开或进入下一个视觉作业区前，必须连续取得这些新画面才开始识别。
# 下置相机保持全程打开；这里的等待用于确认采集仍正常并让曝光稳定。
CAMERA_WARMUP_TIMEOUT_S = 3.0
CAMERA_WARMUP_FRAMES = 3
MODEL_PATH = PROJECT_ROOT / "models" / "best.engine"
CALIBRATION_PATH = PROJECT_ROOT / "config" / "calib_end.yaml"
USE_INTRINSICS = True
# None 表示去畸变后仍使用原标定焦距和光心，不额外改变已经实测好的
# 2.304/2.076 px/mm 比例。录像工具可显式传 --alpha 0~1 调整黑边和视野。
UNDISTORT_ALPHA = None

# ---- 通信 ----
# 完成回执没有总超时：命令只发送一次，之后一直等待正确回执。同组后续
# 动作不会越过；每隔该时间打印一次等待提示，便于判断下位机是否仍忙碌。
# 严禁在等待提示后自动重发相对底盘命令，否则可能造成重复位移。
COMMAND_TIMEOUT_S = 35.0
POLL_INTERVAL_S = 0.03
# 下位机机械臂错误11表示到位超时，错误20表示调平超时；按实车运行要求，
# Z=1时结束本次等待并继续。错误19表示末端调平暂未稳定，Z=1时重发
# 同一条绝对坐标。
# 其他0x10FF错误仍立即终止状态机。
ARM_IGNORED_STATUSES = (11, 20)
ARM_RETRYABLE_STATUS = 19
ARM_RETRY_INTERVAL_S = 0.5

# ---- YOLO 类别 ----
CLASS_NAMES = {
    0: "obstacle_black",
    1: "object_red",
    2: "object_green",
    3: "object_blue",
    4: "object_yellow",
    5: "object_light_blue",
    6: "object_black",
    7: "circle1",
    8: "circle2",
    9: "circle3",
}
MATERIAL_CLASSES = (1, 2, 3, 4, 5, 6)
RING_CLASS_TO_NUMBER = {7: 1, 8: 2, 9: 3}
INFERENCE_SIZE = 960
INFERENCE_CONFIDENCE = 0.25
INFERENCE_IOU = 0.45

# 单类别最低置信度。这里的过滤在统一 TensorRT 检测后端执行，因此 main.py、
# 视觉纠偏以及 tools 下的检测工具都会遵守同一规则。浅蓝色物料仍需
# 置信度达到 0.80；黑色物料和其他类别
# 仍使用上面的通用推理阈值，随后各业务流程还会应用自己的业务阈值。
CLASS_CONFIDENCE_THRESHOLDS = {
    5: 0.80,  # object_light_blue
    6: INFERENCE_CONFIDENCE,  # object_black：使用通用阈值，不额外要求0.90
}

# ---- 稳定检测与闭环纠偏 ----
DETECTION_CONFIDENCE = 0.50
STABLE_FRAMES = 2
STABLE_TOLERANCE_PX = 2.0
ALIGN_TOLERANCE_MM = 8.0
# 单次稳定目标搜索窗口。窗口结束仍未检出时只打印提示并重新搜索；
# 整个纠偏过程没有轮数和总时长限制，只有进入容差范围才会结束。
ALIGN_OBSERVE_WINDOW_S = 3.0
ALIGN_SETTLE_S = 0.20
ALIGN_MAX_STEP_MM = 100.0  # 单轮纠偏安全上限，超出时按方向等比例截断

# 原料区物料专用像素比例（像素/mm）。
STAGE1_MATERIAL_PX_PER_MM = 4.169  # 兼容旧工具，X方向比例
STAGE1_MATERIAL_PX_PER_MM_X = 4.169
STAGE1_MATERIAL_PX_PER_MM_Y = 4.190  # Z=290棋盘平面实测
STAGE1_MATERIAL_IMAGE_X_SIGN = 1.0
STAGE1_MATERIAL_IMAGE_Y_SIGN = -1.0

# 粗加工与精加工圆环/圆盘区域专用像素比例（像素/mm）。
# 严禁与 STAGE1_MATERIAL_PX_PER_MM 混用；二者来自不同工作区域的标定。
RING_PX_PER_MM = 2.076
RING_IMAGE_X_SIGN = 1.0   # 画面右 -> 车体右(+X)
RING_IMAGE_Y_SIGN = -1.0  # 画面上 -> 车体前(+Y)

# 第二轮精加工：第一层物料顶面纠偏的临时像素比例（像素/mm）。
# 当前暂用圆环区域的 2.076；以后完成第一层物料顶面的独立实测后，只修改
# 本参数，不能改 STAGE1_MATERIAL_PX_PER_MM 或 RING_PX_PER_MM 来代替。
STAGE3_STACK_MATERIAL_PX_PER_MM = 2.076
STAGE3_STACK_MATERIAL_IMAGE_X_SIGN = 1.0
STAGE3_STACK_MATERIAL_IMAGE_Y_SIGN = -1.0

# ---- 二维码任务 ----
# 扫码超过20秒、相机未连接或二维码格式不合法时，继续执行默认任务，不能
# 永久卡在扫码区。四组依次为：第一批颜色、第一批圆环位置、第二批颜色、
# 第二批圆环位置。
QR_SCAN_TIMEOUT_S = 20.0
# 二维码可能在第一帧就识别成功。成功后至少保留这段侧边相机实时画面，
# 让网页/自动弹窗有时间完成源切换；相机后台仍持续采集，不是静态截图。
QR_PREVIEW_MIN_VISIBLE_S = 1.5
DEFAULT_TASK_CODE = "123+123+123+123"
TASK_COLOR_NAMES = {
    1: "红色",
    2: "黄色",
    3: "蓝色",
    4: "绿色",
    5: "黑色",
    6: "浅蓝色",
}
# 任务码颜色编号与 YOLO 类别编号不是同一套编号，必须显式转换。
TASK_COLOR_TO_CLASS_ID = {
    1: 1,  # 红色 -> object_red
    2: 4,  # 黄色 -> object_yellow
    3: 3,  # 蓝色 -> object_blue
    4: 2,  # 绿色 -> object_green
    5: 6,  # 黑色 -> object_black
    6: 5,  # 浅蓝色 -> object_light_blue
}

# 网页服务使用 Python 标准库实现。流程完成后主程序继续提供网页，直到
# 操作员按 Ctrl+C；可用 --exit-after-run 在调试时立即退出。
WEB_HOST = "0.0.0.0"
WEB_PORT = 8000
WEB_DISPLAY_HOST = "192.168.55.1"
# False=调试模式：普通最大化窗口，可最小化和关闭；True=比赛kiosk全屏。
# 两种模式都只负责显示，关闭浏览器不会停止main.py或机器人状态机。
DISPLAY_KIOSK_MODE = True
KIOSK_STARTUP_GRACE_S = 2.0
CAMERA_PREVIEW_JPEG_QUALITY = 75
CAMERA_PREVIEW_STARTUP_GRACE_S = 0.5

# ---- 底盘路线：每一项均为相对移动 move_v(X, Y, Z) ----
# 坐标方向以 2026-10-28 实车确认结果为准：
#   +X=向右，-X=向左；+Y=向前，-Y=向后；Z=旋转角度。
# 完整赛道包含两轮“物料盘 -> 粗加工 -> 精加工”，一键启动只等待一次。
# 第一轮先停在扫码位，完成扫码后再进入原料区。
START_TO_SCAN = (
    (190, 190, 0),
    (850, 0, 90),
)
SCAN_TO_RAW = (
    (850, 0, 180),
    (0, 950, 0),
)
RAW_TO_ROUGH = ((0, -1800, 180),)
ROUGH_TO_FINISH = (
    (0, -850, 0),
    (850, 0, -90),
)
# 第一轮精加工结束后，前往第二次物料盘。
FINISH_TO_RAW = (
    (0, -850, 0),
    (950, 0, -90),
)
FINISH_TO_START = (
    (0, -1700, 0),
    (-850, 0, 0),
    (-150, -150, 0),
)

# 两轮进入物料区的路径不同，其余区域间路径相同。
RAW_ENTRY_PATHS = (SCAN_TO_RAW, FINISH_TO_RAW)
PROCESS_CYCLE_COUNT = len(RAW_ENTRY_PATHS)

# ---- 动态避障（九节点导航）----
# 总开关。比赛流程默认启用九节点动态避障。一键启动后先按启停区执行下面
# 对应的进场动作；必须收到0x0011完成回执，才进行V2能力握手并启用避障。
# 避障启用后，只有下位机明确声明支持超声波扫描才允许继续后续路线。
# 下位机能力尚未就绪时持续重试，绝不降级为盲走。
# 仅在确认无障碍的台架调试中使用 --no-avoidance。
USE_AVOIDANCE = True
# 与STM32 Route_RunConfigured一致：启停区1=C，启停区2=I。两个停车区到
# 九节点道路中心的X方向相反；返回停车区时严格取这条动作的反向量。
AVOIDANCE_ENTRY_MOVES = {
    1: (-190, 190, 0),
    2: (190, 190, 0),
}
V2_HANDSHAKE_TIMEOUT_S = 2.0
V2_HANDSHAKE_RETRY_S = 1.0
# 本轮赛场黑色障碍物数量，只能取0、1或2；用于扫描抑制和去重。
EXPECTED_OBSTACLES = 2
# 一键启动0x0020未携带有效启停区时的兜底：1=启停区C，2=启停区I。
AVOIDANCE_START_AREA = 1
# 启停区编号由0x0020帧X值决定，同时用于进场动作、九节点地图初始节点、
# 返回节点以及最后从道路中心退回实际停车区的动作。

# ---- 机械臂与夹爪固定点 ----
# 原料区任务物料盘：三颗均在同一点抓取。
STAGE1_ARM_OBSERVE = (0, 230, 290)
STAGE1_TASK_TRAY_ABOVE = (0, 300, 290)
STAGE1_TASK_TRAY_PICK = (0, 300, 220)

# 按任务颜色抓取时，先回到该观察点。目标物料必须停止转动并保持稳定1秒，
# 才允许机械臂纠偏；纠偏期间重新转动会清空稳定计时并继续等待。
STAGE1_RAW_COLOR_OBSERVE = (0, 330, 290)
STAGE1_RAW_COLOR_PICK_Z = 195
STAGE1_RAW_STATIONARY_SECONDS = 0.1
STAGE1_RAW_STATIONARY_TOLERANCE_PX = 2.0

# 抓放路径的统一安全高度。实际抓放前先到 Z=330，完成后也先抬回
# Z=330，再横向移动，避免机械臂在物料盘或圆环附近低位横移。
ARM_SAFE_Z = 330
# 区域间底盘行驶时，机械臂并行移动到该运输安全位；底盘到位且该动作
# 收到0x0012后，机械臂才从Z=330下降到视觉观察高度。
ARM_TRAVEL = (0, 300, ARM_SAFE_Z)

# 三个车载物料盘的实际抓放点，依次存放第1、2、3颗物料。
# 车载盘与任务物料盘是不同位置，不能混用。
STAGE1_CARRIER_WORK_POSITIONS = (
    (110, 115, 290),
    (-110, 115, 290),
    (-110, -115, 290),
)
STAGE1_CARRIER_SAFE_POSITIONS = tuple(
    (x, y, ARM_SAFE_Z) for x, y, _ in STAGE1_CARRIER_WORK_POSITIONS
)

# 粗/精加工三个圆环位置。
PROCESS_X = (-150, 0, 150)
PROCESS_Y = 300
PROCESS_PLACE_UP_Z = ARM_SAFE_Z
PROCESS_RETRIEVE_UP_Z = ARM_SAFE_Z
# 粗加工两轮都只临时放置，放完会取回，因此实际抓放高度固定为130。
STAGE2_ROUGH_RING_WORK_Z = 130
# 精加工第一轮放在底层，第二轮叠放在第一轮物料上方。
STAGE3_FINISH_RING_WORK_Z_BY_CYCLE = (130, 180)
STAGE1_RAW_GRAB_COUNT = len(STAGE1_CARRIER_WORK_POSITIONS)

# 夹爪就是 X/Y/Z 三字段，不使用时间参数。
# 2026-10-28 实车确认：X=-100 为闭合，X=0 为打开。
GRIPPER_CLOSE = (-100, 0, 0)
GRIPPER_OPEN = (0, 0, 0)
# 仅原料抓取：闭合回执后额外保持；place1和主流程共用。
STAGE1_RAW_GRIP_SETTLE_S = 0.5
# 放到车载盘：松开回执后额外保持，再抬臂或返回观察位。
STAGE1_RAW_RELEASE_SETTLE_S = 0.1

# 原料盘三固定预定位点，机械臂绝对 XY，单位 mm；下方朝向机器人。
STAGE1_RAW_SLOT_XY = {
    "bottom": (0.0, 230.0),
    "upper_left": (-86.6, 380.0),
    "upper_right": (86.6, 380.0),
}
# 粗定位估计到固定点的最大距离、最近两点距离差下限，避免边界误判。
STAGE1_RAW_SLOT_MAX_ERROR_MM = 75.0
STAGE1_RAW_SLOT_MIN_MARGIN_MM = 20.0
# 抓取高度下的跟随比例；暂沿用原比例，须按实际相机到物料距离标定。
STAGE1_RAW_FOLLOW_PX_PER_MM = 1.0

# Z=205棋盘纸平面实测近似比例；物料顶面不同高度时需重新标定。
STAGE1_RAW_FOLLOW_PX_PER_MM_X = 8.975
STAGE1_RAW_FOLLOW_PX_PER_MM_Y = 9.225
STAGE1_RAW_FOLLOW_MAX_STEP_MM = 50.0

# 抓取点跟随的静止判定时长，独立于观察位等待。
STAGE1_RAW_FOLLOW_STATIONARY_SECONDS = 0.1

# 丢失目标后沿圆弧寻找；圆心自动取RAW_COLOR_OBSERVE的XY。
STAGE1_RAW_SEARCH_RADIUS_MM = 100.0
STAGE1_RAW_SEARCH_STEP_DEG = 5.0
STAGE1_RAW_SEARCH_LOST_DELAY_S = 0.15
STAGE1_RAW_SEARCH_DIRECTION_MIN_DEG = 0.5
STAGE1_RAW_SEARCH_DIRECTION_MAX_GAP_S = 1.0
STAGE1_RAW_SEARCH_RADIAL_TOLERANCE_MM = 40.0

# 检测到位移后只短时观察即继续跟随；静止判定仍使用0.3秒。
STAGE1_RAW_FOLLOW_MOVING_OBSERVE_S = 0.08

# 当前启用：观察0.5秒后按转向跳到下一个120度固定点，不做小步跟随。
STAGE1_RAW_NEXT_SLOT_OBSERVE_S = 0.1  # 固定抓取点连续静止判定
STAGE1_RAW_NEXT_SLOT_MIN_ANGLE_DEG = 2.0

# 固定抓取点抗抖动：在静止窗口内，X/Y 相对参考点各允许偏移6像素。
STAGE1_RAW_PICK_STATIONARY_TOLERANCE_PX = 6.0
# 抓取点连续缺帧/丢失目标超过此时间才回观察位；重新识别后清零。
STAGE1_RAW_PICK_LOST_TIMEOUT_S = 1.0

# 原料区底盘闭环到位标准：X和Y误差分别不超过此值即继续后续流程。
STAGE1_RAW_ALIGN_TOLERANCE_MM = 10.0

# 从车载物料盘夹取后，原位沿Z轴抬高的距离（mm）。
CARRIER_PICK_LIFT_MM = 50

# ---- 新增：粗加工车载盘取料专项流程；不影响原料区参数 ----
STAGE2_ROUGH_TEST_OBSERVE = (0, 270, 290)
STAGE2_ROUGH_TEST_ALIGN_TOLERANCE_MM = 10.0
STAGE2_ROUGH_TEST_ALIGN_MAX_STEP_MM = 100.0
STAGE2_ROUGH_TEST_ALIGN_WINDOW_S = 5.0
STAGE2_ROUGH_TEST_ALIGN_SETTLE_S = 0.0
STAGE2_ROUGH_TEST_RING_PX_PER_MM = 2.076
STAGE2_ROUGH_TEST_RING_X_SIGN = 1.0
STAGE2_ROUGH_TEST_RING_Y_SIGN = -1.0
STAGE2_ROUGH_TEST_CARRIER_PICK = ((110, 115, 275), (-110, 115, 275), (-110, -115, 275))
STAGE2_ROUGH_TEST_PICK_LIFT_MM = 60
# 位置槽1=右、2=中、3=左；实物圆环数字依次为3、2、1。
STAGE2_ROUGH_TEST_RING_CENTER_XY = (0, 270)
STAGE2_ROUGH_TEST_RING_SPACING_MM = 150
STAGE2_ROUGH_TEST_RING_X_DIRECTION = 1
STAGE2_ROUGH_TEST_RING_PLACE_Z = 118
STAGE2_ROUGH_TEST_TRANSFER_Z = 330
STAGE2_ROUGH_TEST_PLACE_ORDER = (1, 2, 3)

# 粗加工三圆心连线相对图像X轴的角度容差（度）。
STAGE2_ROUGH_TEST_ANGLE_TOLERANCE_DEG = 0.5
STAGE2_ROUGH_TEST_ANGLE_MAX_STEP_DEG = 5
# 图像Y向下，底盘正转角为逆时针；正图像斜率需负转角纠正。
STAGE2_ROUGH_TEST_ANGLE_COMMAND_SIGN = -1.0

# 粗加工仅XY纠偏；保留角度参数以便后续启用。
STAGE2_ROUGH_TEST_ANGLE_ENABLED = False

# 粗加工实际放料坐标：依次为1、2、3号圆，可独立修改每个XYZ（mm）。
# 当前流程直接读取此参数；旧中心点/间距/放料高度参数保留但不再决定放料点。
STAGE2_ROUGH_TEST_PLACE_POSITIONS = (
    (150, 275, 128),  # 1号放料点
    (0, 270, 128),  # 2号放料点
    (-150, 270, 128),  # 3号放料点
)

# 粗加工抓回：在当前圆环放料XYZ基础上调整抓取Z（mm），默认同高度。
STAGE2_ROUGH_TEST_RETRIEVE_Z_OFFSET_MM = 0

# 粗加工放回车载盘：复制转盘取料流程当前的放料点和抬高点，独立可调。
STAGE2_ROUGH_TEST_CARRIER_RETURN_POSITIONS = ((110, 115, 300), (-110, 115, 300), (-110, -115, 300))
STAGE2_ROUGH_TEST_CARRIER_RETURN_SAFE_POSITIONS = ((110, 115, 330), (-110, 115, 330), (-110, -115, 330))

# 转盘抓取后，先到车载盘放料点正上方的高度差（mm）。
STAGE1_CARRIER_APPROACH_HEIGHT_MM = 50

# 2026-11-03：Z118、20mm棋盘格、去畸变1280x720，8帧实测。
STAGE2_ROUGH_TEST_LOW_CALIBRATION_Z = 118
STAGE2_ROUGH_TEST_LOW_PX_PER_MM_X = 4.552000
STAGE2_ROUGH_TEST_LOW_PX_PER_MM_Y = 4.562099

# 按PLACE_POSITIONS位置顺序（右、中、左）的实物圆环编号。
STAGE2_ROUGH_TEST_RING_DIGITS_BY_POSITION = (3, 2, 1)

# 高位及三个低位观察共用：连续帧圆心稳定容差，单位像素。
STAGE2_ROUGH_TEST_STABLE_TOLERANCE_PX = 5.0

# 精加工两轮专项独立参数；第二轮Z180比例为20mm棋盘格8帧实测。
STAGE3_FINISH_TEST_ALIGN_MAX_STEP_MM = 100.0
STAGE3_FINISH_TEST_ALIGN_SETTLE_S = 0.0
STAGE3_FINISH_TEST_ALIGN_TOLERANCE_MM = 10.0
STAGE3_FINISH_TEST_ALIGN_WINDOW_S = 5.0
STAGE3_FINISH_TEST_ANGLE_COMMAND_SIGN = -1.0
STAGE3_FINISH_TEST_ANGLE_ENABLED = False
STAGE3_FINISH_TEST_ANGLE_MAX_STEP_DEG = 5
STAGE3_FINISH_TEST_ANGLE_TOLERANCE_DEG = 0.5
STAGE3_FINISH_TEST_CARRIER_PICK = ((110, 115, 275), (-110, 115, 275), (-110, -115, 275))
STAGE3_FINISH_TEST_OBSERVE = (0, 270, 290)
STAGE3_FINISH_TEST_PICK_LIFT_MM = 60
STAGE3_FINISH_TEST_PLACE_ORDER = (1, 2, 3)
STAGE3_FINISH_TEST_PLACE_POSITIONS = ((150, 270, 128), (0, 270, 128), (-150, 270, 128))
STAGE3_FINISH_TEST_PLACE_Z_BY_CYCLE = (128, 185)
STAGE3_FINISH_TEST_PX_PER_MM_BY_CYCLE = ((4.552, 4.562099), (3.132034, 3.150387))
STAGE3_FINISH_TEST_RING_CENTER_XY = (0, 270)
STAGE3_FINISH_TEST_RING_DIGITS_BY_POSITION = (3, 2, 1)
STAGE3_FINISH_TEST_RING_PX_PER_MM = 2.076
STAGE3_FINISH_TEST_RING_SPACING_MM = 150
STAGE3_FINISH_TEST_RING_X_DIRECTION = 1
STAGE3_FINISH_TEST_RING_X_SIGN = 1.0
STAGE3_FINISH_TEST_RING_Y_SIGN = -1.0
STAGE3_FINISH_TEST_STABLE_TOLERANCE_PX = 5.0
STAGE3_FINISH_TEST_TRANSFER_Z = 330
