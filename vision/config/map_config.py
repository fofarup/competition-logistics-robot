"""九节点避障地图的唯一配置，参数来源于STM32 ``Route.c``。"""

FIELD_MM = 2400.0
EDGE_LENGTH_MM = 850
B_DOCK_MM = 100.0
GRID_MARGIN_MM = (FIELD_MM - 2 * EDGE_LENGTH_MM) / 2

# 边编号必须保持与下位机Route.c一致，便于两端日志直接对照。
EDGES = (
    (0, 1),  # 0 A-B
    (1, 2),  # 1 B-C
    (3, 4),  # 2 D-E
    (4, 5),  # 3 E-F
    (6, 7),  # 4 G-H
    (7, 8),  # 5 H-I
    (0, 3),  # 6 A-D
    (3, 6),  # 7 D-G
    (1, 4),  # 8 B-E
    (4, 7),  # 9 E-H
    (2, 5),  # 10 C-F
    (5, 8),  # 11 F-I
)
EDGE_LENGTHS_MM = (EDGE_LENGTH_MM,) * len(EDGES)

BOUNDARY_INSET_MM = 150.0
BOUNDARY_TOLERANCE_MM = 60.0
SENSOR_OFFSETS_MM = {
    0: 140.0,  # front
    1: 140.0,  # left
    2: 140.0,  # rear
}

SCAN_TIMEOUT_MS = 1800
SCAN_MAX_SAMPLES = 3
# 与下位机Route.c的ROUTE_MAX_DECISIONS一致；超过后按规划循环/无路停止。
MAX_NAVIGATION_DECISIONS = 48

# 一条move_v最多跨越两条同方向网格边。障碍尚未找齐时，第二条边必须已
# 确认畅通；场上两个障碍都确认后可抑制余下扫描并合并为1700mm长路段。
MAX_MERGED_EDGES = 2
MAX_MERGED_DISTANCE_MM = EDGE_LENGTH_MM * MAX_MERGED_EDGES

# B、F、H、D及回程C/I的规定服务朝向：北0、东1、南2、西3。
SERVICE_HEADINGS = {
    1: 0,  # B物料盘朝北
    3: 3,  # D精加工朝西
    5: 2,  # F扫码朝南
    7: 2,  # H粗加工朝南
    2: 3,  # C启停区朝西
    8: 3,  # I启停区朝西
}

# 一键启动0x0020的X值 -> 启停区节点：1=启停区C，2=启停区I。
START_AREA_NODES = {1: 2, 2: 8}

# 状态机各区域行驶键 -> (目标节点, 到位朝向)；节点为None表示按一键
# 启动的启停区动态解析为C或I。与Route.c任务点顺序一致：
# F扫码 -> B取料 -> H粗加工 -> D精加工 -> 原启停区。
TRANSIT_TARGETS = {
    "TO_SCAN": (5, SERVICE_HEADINGS[5]),   # F 扫码，朝南
    "TO_RAW": (1, SERVICE_HEADINGS[1]),    # B 物料盘，朝北
    "TO_ROUGH": (7, SERVICE_HEADINGS[7]),  # H 粗加工，朝南
    "TO_FINISH": (3, SERVICE_HEADINGS[3]),  # D 精加工，朝西
    "RETURN_START": (None, 3),             # 启停区C/I，朝西
}
