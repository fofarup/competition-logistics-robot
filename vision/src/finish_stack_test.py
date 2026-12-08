"""精加工专项：中心圆闭环纠偏，从车载盘依次取料放到1/2/3圆心。"""
import math
import time
import config.settings as C
from src.workflows import AlignmentError

def ring_xy(number):
    if number not in (1, 2, 3):
        raise ValueError("圆环编号必须为1/2/3")
    x, y = C.STAGE3_FINISH_TEST_RING_CENTER_XY
    return (x + (2-number)*C.STAGE3_FINISH_TEST_RING_SPACING_MM*C.STAGE3_FINISH_TEST_RING_X_DIRECTION, y)

def select_aligned_rings(vision, frame):
    """同一帧的三个圆心拟合主轴，同时测量2号圆中心偏差。"""
    from types import SimpleNamespace
    rings = vision.ring_detector.detect(frame)
    if set(rings) != {1, 2, 3}:
        return None
    points = [rings[n].center for n in (1, 2, 3)]
    if not all(math.isfinite(float(v)) for p in points for v in p):
        return None
    if not min(points[0][0], points[2][0]) < points[1][0] < max(points[0][0], points[2][0]):
        return None
    mx = sum(p[0] for p in points)/3
    my = sum(p[1] for p in points)/3
    xx = sum((p[0]-mx)**2 for p in points)
    yy = sum((p[1]-my)**2 for p in points)
    xy = sum((p[0]-mx)*(p[1]-my) for p in points)
    if xx+yy < 1:
        return None
    angle = math.degrees(0.5*math.atan2(2*xy, xx-yy))
    cx,cy,dx,dy = vision.center_and_offset(*points[1], frame.shape)
    return SimpleNamespace(cx=cx, cy=cy, dx=dx, dy=dy, class_id=2,
                           source="rough_three_ring_fit", angle_deg=angle)

def combined_correction(x, y, image_angle):
    """按当前车体坐标发出平移和转角，补偿观察点绕底盘转动的位移。"""
    angle_ok = (not C.STAGE3_FINISH_TEST_ANGLE_ENABLED or
                abs(image_angle) <= C.STAGE3_FINISH_TEST_ANGLE_TOLERANCE_DEG)
    xy_ok = abs(x) < C.STAGE3_FINISH_TEST_ALIGN_TOLERANCE_MM and abs(y) < C.STAGE3_FINISH_TEST_ALIGN_TOLERANCE_MM
    if angle_ok and xy_ok:
        return None
    yaw = 0
    if not angle_ok:
        requested = C.STAGE3_FINISH_TEST_ANGLE_COMMAND_SIGN*image_angle
        limit = C.STAGE3_FINISH_TEST_ANGLE_MAX_STEP_DEG
        requested = max(-limit,min(limit,requested))
        # V1协议Z字段为整数度，避免截断成0后无法纠偏。
        yaw = int(math.copysign(max(1, math.floor(abs(requested)+0.5)),requested))
    theta = math.radians(yaw)
    ox,oy = C.STAGE3_FINISH_TEST_OBSERVE[:2]
    x += ox - (math.cos(theta)*ox-math.sin(theta)*oy)
    y += oy - (math.sin(theta)*ox+math.cos(theta)*oy)
    distance = math.hypot(x,y)
    if distance > C.STAGE3_FINISH_TEST_ALIGN_MAX_STEP_MM:
        ratio = C.STAGE3_FINISH_TEST_ALIGN_MAX_STEP_MM/distance
        x *= ratio
        y *= ratio
    return round(x),round(y),yaw

def measure_place(camera, vision, number, nominal, cycle):
    # number为位置槽号；实物数字从左到右是1、2、3。
    expected_digit = C.STAGE3_FINISH_TEST_RING_DIGITS_BY_POSITION[number-1]
    import cv2
    from dataclasses import replace
    from types import SimpleNamespace
    from src.ring_detector import RingCheck1Detector
    sx, sy = C.STAGE3_FINISH_TEST_PX_PER_MM_BY_CYCLE[cycle]
    if min(sx,sy) <= 0 or nominal[2] != C.STAGE3_FINISH_TEST_PLACE_Z_BY_CYCLE[cycle]:
        raise ValueError("观察高度必须与对应轮次标定一致")
    from tools import ring_check1
    config = replace(vision.ring_detector.config, no_order_recovery=True, keep_unknown=True)
    factor = C.STAGE3_FINISH_TEST_RING_PX_PER_MM / ((sx+sy)/2)
    def select(frame):
        small = cv2.resize(frame, None, fx=factor, fy=factor)
        # 仅拟合并组合多条同心椭圆，不执行数字分类。
        analysis = small if config.no_relight else ring_check1.software_relight(small)
        ellipses = ring_check1.fit_ellipses(
            analysis, config.major_lo, config.major_hi,
            axis_ratio_lo=config.axis_ratio_lo, cover_lo=config.cover_lo,
            cover_hi=config.cover_hi, morph_kernel=config.morph_kernel,
            adapt_block=config.adapt_block, adapt_c=config.adapt_c)
        markers = ring_check1.group_concentric(ellipses, config.min_rings, group_dist=config.group_dist)
        candidates = []
        for center, outer, inner, count, points in markers:
            major, minor, angle = outer
            if minor / major < config.marker_axis_ratio_lo:
                continue
            theta = math.radians(angle)
            rx = math.hypot(major/2*math.cos(theta), minor/2*math.sin(theta))
            ry = math.hypot(major/2*math.sin(theta), minor/2*math.cos(theta))
            if center[0]-rx<0 or center[1]-ry<0 or center[0]+rx>=small.shape[1] or center[1]+ry>=small.shape[0]:
                continue
            px = center[0]*frame.shape[1]/small.shape[1]
            py = center[1]*frame.shape[0]/small.shape[0]
            cx,cy,dx,dy = vision.center_and_offset(px,py,frame.shape)
            candidates.append(SimpleNamespace(cx=cx,cy=cy,dx=dx,dy=dy,class_id=number))
        # 名义位置已经对准对应圆环，选择离目标像素中心最近的完整圆环。
        return min(candidates,key=lambda t:t.dx*t.dx+t.dy*t.dy) if candidates else None
    while True:
        target,_ = vision.wait_for_stable(camera,select,C.STAGE3_FINISH_TEST_ALIGN_WINDOW_S,tolerance_px=C.STAGE3_FINISH_TEST_STABLE_TOLERANCE_PX)
        if target is None:
            print(f"[精加工] 等待低位{expected_digit}号圆稳定识别")
            continue
        dx = C.STAGE3_FINISH_TEST_RING_X_SIGN*target.dx/sx
        dy = C.STAGE3_FINISH_TEST_RING_Y_SIGN*target.dy/sy
        if not all(math.isfinite(v) for v in (dx,dy)) or math.hypot(dx,dy)>C.STAGE3_FINISH_TEST_ALIGN_MAX_STEP_MM:
            raise AlignmentError("低位圆环偏移无效或超出范围")
        place = (round(nominal[0]+dx),round(nominal[1]+dy),nominal[2])
        print(f"[精加工] {expected_digit}号圆误差=({target.dx:+.2f},{target.dy:+.2f})px，保存偏移=({dx:+.2f},{dy:+.2f})mm，放料={place}，此时不纠偏移动")
        return place

def select_stack_colors(vision, frame, carrier_colors):
    from types import SimpleNamespace
    detections=[d for d in vision.backend.infer(frame,classes=list(C.MATERIAL_CLASSES)) if d.conf>=C.DETECTION_CONFIDENCE]
    expected=[C.TASK_COLOR_TO_CLASS_ID[c] for c in carrier_colors]
    colors_match = len(detections)==3 and sorted(d.cls_id for d in detections)==sorted(expected)
    detections.sort(key=lambda d:(d.xyxy[0]+d.xyxy[2])/2)
    # 第二轮码垛时三个圆环已被第一层物料压住，底盘纠偏只认三颗物料的
    # 中间一颗，不再拟合任何圆心；不足三颗就返回None继续等，不退回圆环。
    if len(detections)!=3:
        print(f"[码垛诊断] 物料仅识别到{len(detections)}颗（需3颗），暂不能用中间物料对中；继续等待")
        return None
    association_ok = colors_match
    inverse={v:k for k,v in C.TASK_COLOR_TO_CLASS_ID.items()}
    colors=tuple(inverse[d.cls_id] for d in detections)
    x1,y1,x2,y2=detections[1].xyxy
    cx,cy,dx,dy=vision.center_and_offset((x1+x2)/2,(y1+y2)/2,frame.shape)
    return SimpleNamespace(cx=cx,cy=cy,dx=dx,dy=dy,class_id=colors,color_positions=dict(zip(colors,(3,2,1))) if association_ok else None,source="stack_middle_material")


def wait_stack_colors(camera,vision,carrier_colors):
    deadline=time.monotonic()+C.STAGE3_FINISH_TEST_ALIGN_WINDOW_S
    previous=None; count=0; last_id=None
    while time.monotonic()<deadline:
        frame_id,frame=camera.read_latest(timeout=0.2,after_id=last_id,with_id=True)
        if frame is None: continue
        last_id=frame_id
        target=select_stack_colors(vision,frame,carrier_colors)
        if target is None:
            previous=None;count=0;continue
        if previous is not None and target.class_id==previous.class_id and abs(target.cx-previous.cx)<C.STAGE3_FINISH_TEST_STABLE_TOLERANCE_PX and abs(target.cy-previous.cy)<C.STAGE3_FINISH_TEST_STABLE_TOLERANCE_PX:
            count+=1
        else: count=1
        previous=target
        if count>=C.STABLE_FRAMES: return target
    return None


def execute(motion, camera, vision, status, carrier_colors):
    if len(carrier_colors)!=3 or len(set(carrier_colors))!=3:
        raise ValueError("本次三盘颜色必须各不相同")
    if any(min(pair) <= 0 for pair in C.STAGE3_FINISH_TEST_PX_PER_MM_BY_CYCLE):
        raise ValueError("请先完成两轮观察高度的棋盘格标定")
    status.set_phase("精加工：中间物料底盘纠偏")
    motion.arm(C.STAGE3_FINISH_TEST_OBSERVE, "精加工高位观察")
    while True:
        target = wait_stack_colors(camera,vision,carrier_colors)
        if target is None:
            print("[精加工] 等待底层三颗物料稳定识别（第二轮按中间物料对中，不依赖圆环）")
            continue
        # 第二层码垛按物料对中，换算用暂存区物料标定，不用圆环标定。
        scale = C.STAGE3_STACK_MATERIAL_PX_PER_MM
        if scale <= 0:
            raise ValueError("精加工物料像素比例必须大于0")
        x = C.STAGE3_STACK_MATERIAL_IMAGE_X_SIGN*target.dx/scale
        y = C.STAGE3_STACK_MATERIAL_IMAGE_Y_SIGN*target.dy/scale
        if not math.isfinite(x) or not math.isfinite(y):
            raise AlignmentError("精加工纠偏位移无效")
        print(f"[精加工] 中间物料误差X={x:+.1f}mm Y={y:+.1f}mm")
        command = combined_correction(x,y,0.0)
        print(f"[码垛] 偏移=({x:+.2f},{y:+.2f})mm；底层左中右颜色={target.class_id}；车载盘输入={tuple(carrier_colors)}")
        if command is None:
            if target.color_positions is None:
                print("[码垛] 底盘已对准，颜色输入不匹配，暂停取料")
                continue
            color_positions=dict(target.color_positions)
            print(f"[码垛] 高位确认颜色→位置槽：{color_positions}，只放第二层")
            break
        motion.drive(*command, "精加工XY与车身角度联合纠偏" if C.STAGE3_FINISH_TEST_ANGLE_ENABLED else "精加工XY纠偏")
        time.sleep(C.STAGE3_FINISH_TEST_ALIGN_SETTLE_S)
    placement = {}
    motion.gripper(C.GRIPPER_OPEN, "开始取料前打开夹爪")
    for cycle in (1,):
        print(f"精加工第{cycle+1}轮，放料Z={C.STAGE3_FINISH_TEST_PLACE_Z_BY_CYCLE[cycle]}")
        for index,color in enumerate(carrier_colors):
            number = color_positions[color]
            base = C.STAGE3_FINISH_TEST_PLACE_POSITIONS[number-1]
            nominal = (base[0], base[1], C.STAGE3_FINISH_TEST_PLACE_Z_BY_CYCLE[cycle])
            motion.arm(nominal, f"位置{number}低位观察：实物{C.STAGE3_FINISH_TEST_RING_DIGITS_BY_POSITION[number-1]}号圆")
            place = measure_place(camera,vision,number,nominal,cycle)
            placement[number] = place
            status.set_phase(f"精加工：车载盘{index+1}取料放入{number}号圆")
            pick = C.STAGE3_FINISH_TEST_CARRIER_PICK[index]
            lift = (pick[0],pick[1],pick[2]+C.STAGE3_FINISH_TEST_PICK_LIFT_MM)
            motion.arm(lift, "车载盘取料上方")
            motion.arm(pick, f"车载盘{index+1}取料高度")
            motion.gripper(C.GRIPPER_CLOSE, "夹取物料")
            motion.arm(lift, "夹取后原位抬高")
            above = (place[0],place[1],C.STAGE3_FINISH_TEST_TRANSFER_Z)
            motion.arm(above, "修正放料点上方")
            motion.arm(place, f"{number}号圆修正位置放料")
            motion.gripper(C.GRIPPER_OPEN, "放下物料")
    status.mark_complete()
    print("精加工完成：已按车载盘顺序完成第二层同色码垛，共三颗，不抓回")
