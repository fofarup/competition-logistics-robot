"""粗加工专项：中心圆闭环纠偏，从车载盘依次取料放到1/2/3圆心。"""
import math
import time
import config.settings as C
from src.workflows import AlignmentError


def ring_xy(number):
    if number not in (1, 2, 3):
        raise ValueError("圆环编号必须为1/2/3")
    x, y = C.STAGE2_ROUGH_TEST_RING_CENTER_XY
    return (x + (2-number)*C.STAGE2_ROUGH_TEST_RING_SPACING_MM*C.STAGE2_ROUGH_TEST_RING_X_DIRECTION, y)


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
    angle_ok = (not C.STAGE2_ROUGH_TEST_ANGLE_ENABLED or
                abs(image_angle) <= C.STAGE2_ROUGH_TEST_ANGLE_TOLERANCE_DEG)
    xy_ok = abs(x) < C.STAGE2_ROUGH_TEST_ALIGN_TOLERANCE_MM and abs(y) < C.STAGE2_ROUGH_TEST_ALIGN_TOLERANCE_MM
    if angle_ok and xy_ok:
        return None
    yaw = 0
    if not angle_ok:
        requested = C.STAGE2_ROUGH_TEST_ANGLE_COMMAND_SIGN*image_angle
        limit = C.STAGE2_ROUGH_TEST_ANGLE_MAX_STEP_DEG
        requested = max(-limit,min(limit,requested))
        # V1协议Z字段为整数度，避免截断成0后无法纠偏。
        yaw = int(math.copysign(max(1, math.floor(abs(requested)+0.5)),requested))
    theta = math.radians(yaw)
    ox,oy = C.STAGE2_ROUGH_TEST_OBSERVE[:2]
    x += ox - (math.cos(theta)*ox-math.sin(theta)*oy)
    y += oy - (math.sin(theta)*ox+math.cos(theta)*oy)
    distance = math.hypot(x,y)
    if distance > C.STAGE2_ROUGH_TEST_ALIGN_MAX_STEP_MM:
        ratio = C.STAGE2_ROUGH_TEST_ALIGN_MAX_STEP_MM/distance
        x *= ratio
        y *= ratio
    return round(x),round(y),yaw


def classify_low_digit(frame, center, outer):
    import cv2
    from tools import ring_check1
    result = ring_check1.classify_digit(frame,center,outer)
    if result[0] is not None:
        return result
    gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
    enhanced=cv2.createCLAHE(clipLimit=2.5,tileGridSize=(8,8)).apply(gray)
    for ratio in (0.20,0.19):
        radius=max(8,int(min(outer[:2])*ratio))
        item=ring_check1._classify_digit_window(frame,enhanced,center,outer,(radius,radius),True,ring_check1.SOFT_MATCH_MIN,ring_check1.SOFT_MATCH_MARGIN)
        if item[0] is not None:return item
    best = {}
    for angle in (-30,30,-15,15,-45,45):
        matrix=cv2.getRotationMatrix2D(center,angle,1.0)
        rotated=cv2.warpAffine(frame,matrix,(frame.shape[1],frame.shape[0]),borderValue=(255,255,255))
        item=ring_check1.classify_digit(rotated,center,outer)
        if item[0] is not None and (item[0] not in best or item[2]>best[item[0]][2]):
            best[item[0]]=item
    ranked=sorted(best.values(),key=lambda item:item[2],reverse=True)
    if not ranked or (len(ranked)>1 and ranked[0][2]-ranked[1][2]<ring_check1.SOFT_MATCH_MARGIN):
        return None,None,0.0
    return ranked[0]


def wait_ring_identity(camera, selector):
    deadline = time.monotonic()+C.STAGE2_ROUGH_TEST_ALIGN_WINDOW_S
    previous = None
    count = 0
    last_id = None
    while time.monotonic()<deadline:
        last_id, frame = camera.read_latest(timeout=0.2,after_id=last_id,with_id=True)
        if frame is None: continue
        target = selector(frame)
        if target is None:
            previous=None; count=0
            continue
        if previous is not None and target.class_id==previous.class_id and abs(target.cx-previous.cx)<C.STAGE2_ROUGH_TEST_STABLE_TOLERANCE_PX and abs(target.cy-previous.cy)<C.STAGE2_ROUGH_TEST_STABLE_TOLERANCE_PX:
            count+=1
        else: count=1
        previous=target
        if count>=C.STABLE_FRAMES: return target,frame
    return None,None


def measure_place(camera, vision, number, nominal):
    # number为位置槽号；实物数字从左到右是1、2、3。
    expected_digit = C.STAGE2_ROUGH_TEST_RING_DIGITS_BY_POSITION[number-1]
    import cv2
    from dataclasses import replace
    from types import SimpleNamespace
    from src.ring_detector import RingCheck1Detector
    sx, sy = C.STAGE2_ROUGH_TEST_LOW_PX_PER_MM_X, C.STAGE2_ROUGH_TEST_LOW_PX_PER_MM_Y
    if min(sx,sy) <= 0 or nominal[2] != C.STAGE2_ROUGH_TEST_LOW_CALIBRATION_Z:
        raise ValueError("低位观察高度必须与Z118标定一致")
    from tools import ring_check1
    config = replace(vision.ring_detector.config, no_order_recovery=True, keep_unknown=True)
    factor = C.STAGE2_ROUGH_TEST_RING_PX_PER_MM / ((sx+sy)/2)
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
        target,_ = wait_ring_identity(camera,select)
        if target is None:
            print(f"[粗加工] 等待低位{expected_digit}号圆稳定识别")
            continue
        dx = C.STAGE2_ROUGH_TEST_RING_X_SIGN*target.dx/sx
        dy = C.STAGE2_ROUGH_TEST_RING_Y_SIGN*target.dy/sy
        if not all(math.isfinite(v) for v in (dx,dy)) or math.hypot(dx,dy)>C.STAGE2_ROUGH_TEST_ALIGN_MAX_STEP_MM:
            raise AlignmentError("低位圆环偏移无效或超出范围")
        place = (round(nominal[0]+dx),round(nominal[1]+dy),nominal[2])
        print(f"[粗加工] {expected_digit}号圆误差=({target.dx:+.2f},{target.dy:+.2f})px，保存偏移=({dx:+.2f},{dy:+.2f})mm，放料={place}，此时不纠偏移动")
        return place


def select_high_centers(vision,frame):
    from types import SimpleNamespace
    from tools import ring_check1 as r
    cfg=vision.ring_detector.config
    image=frame if cfg.no_relight else r.software_relight(frame)
    ellipses=r.fit_ellipses(image,cfg.major_lo,cfg.major_hi,axis_ratio_lo=cfg.axis_ratio_lo,cover_lo=cfg.cover_lo,cover_hi=cfg.cover_hi,morph_kernel=cfg.morph_kernel,adapt_block=cfg.adapt_block,adapt_c=cfg.adapt_c)
    markers=r.group_concentric(ellipses,cfg.min_rings,group_dist=cfg.group_dist)
    rings=[m for m in markers if m[1][1]/m[1][0]>=cfg.marker_axis_ratio_lo]
    if len(rings)!=3:return None
    rings.sort(key=lambda m:m[0][0])
    cx,cy,dx,dy=vision.center_and_offset(*rings[1][0],frame.shape)
    angle=math.degrees(math.atan2(rings[2][0][1]-rings[0][0][1],rings[2][0][0]-rings[0][0][0]))
    return SimpleNamespace(cx=cx,cy=cy,dx=dx,dy=dy,class_id=0,angle_deg=angle)


def identify_high_positions(camera,vision):
    print("底盘纠偏到位，保持当前高度，开始确认三个数字")
    while True:
        target,_=wait_ring_identity(camera,lambda frame:select_high_rings(vision,frame,camera))
        if target is not None:return dict(target.ring_positions)
        print("[数字识别] 等待1、2、3完整识别；底盘保持不动")


def select_high_rings(vision, frame, camera=None):
    import cv2
    from dataclasses import replace
    from types import SimpleNamespace
    from tools import ring_check1
    config=replace(vision.ring_detector.config,no_order_recovery=True,keep_unknown=True)
    results,_,_=ring_check1.analyze(frame,config)
    candidates=[]
    unknown=[]
    canvas=frame.copy()
    for center,outer,inner,count,points,digit,box,confidence in results:
        if digit not in ('1','2','3'):
            digit,_,confidence=classify_low_digit(frame,center,outer)
        valid=digit in ('1','2','3')
        color=(0,220,0) if valid else (0,0,255)
        cx,cy=map(lambda v:int(round(v)),center)
        radius=max(12,int(min(outer[:2])*0.24))
        left,top=max(0,cx-radius),max(0,cy-radius)
        right,bottom=min(canvas.shape[1]-1,cx+radius),min(canvas.shape[0]-1,cy+radius)
        cv2.ellipse(canvas,(tuple(map(float,center)),tuple(map(float,outer[:2])),float(outer[2])),color,2)
        cv2.rectangle(canvas,(left,top),(right,bottom),color,2)
        cv2.drawMarker(canvas,(cx,cy),(0,255,255),cv2.MARKER_CROSS,18,2)
        label=f"ID {digit} ({confidence:.2f})" if valid else "ID ?"
        cv2.putText(canvas,label,(left,max(18,top-8)),cv2.FONT_HERSHEY_SIMPLEX,.6,color,2)
        cv2.putText(canvas,f"C=({cx},{cy})",(left,min(canvas.shape[0]-8,bottom+20)),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,255),1)
        if valid:
            candidates.append((center,int(digit)))
        else:
            unknown.append((center,left,top,right,bottom))
    inferred=None
    if len(results)==3 and len(candidates)==2 and len({d for _,d in candidates})==2 and len(unknown)==1:
        inferred=({1,2,3}-{d for _,d in candidates}).pop()
        center,left,top,right,bottom=unknown[0]
        candidates.append((center,inferred))
        cv2.rectangle(canvas,(left,top),(right,bottom),(0,165,255),2)
        cv2.putText(canvas,f"INFER {inferred}",(left,min(canvas.shape[0]-5,bottom+40)),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,165,255),2)
    missing=sorted({1,2,3}-{d for _,d in candidates})
    duplicate=len(candidates)!=len({d for _,d in candidates})
    text=f"RINGS {len(results)} | MISSING: {','.join(map(str,missing)) or 'none'}"
    if duplicate:text+=' | DUPLICATE ID'
    if inferred is not None:text+=f' | INFERRED: {inferred}'
    cv2.putText(canvas,text,(16,30),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,255,255),2)
    _,_,dx,dy=vision.center_and_offset(0,0,frame.shape)
    cv2.drawMarker(canvas,(round(-dx),round(-dy)),(255,255,0),cv2.MARKER_CROSS,22,2)
    if camera is not None:
        camera.ring_preview=(time.monotonic(),canvas)
    if len(results)!=3 or len(candidates)!=3 or {d for _,d in candidates}!={1,2,3}:
        return None
    candidates.sort(key=lambda item:item[0][0])
    # 像素X正对应机械臂X正：左、中、右对应位置槽3、2、1。
    mapping={digit:slot for (center,digit),slot in zip(candidates,(3,2,1))}
    center=candidates[1][0]
    cx,cy,dx,dy=vision.center_and_offset(*center,frame.shape)
    points=[c for c,d in candidates]
    angle=math.degrees(math.atan2(points[2][1]-points[0][1],points[2][0]-points[0][0]))
    return SimpleNamespace(cx=cx,cy=cy,dx=dx,dy=dy,class_id=tuple(d for c,d in candidates),ring_positions=mapping,angle_deg=angle)


def execute(motion, camera, vision, status):
    status.set_phase("粗加工：中心2号圆底盘纠偏")
    motion.arm(C.STAGE2_ROUGH_TEST_OBSERVE, "粗加工中心圆观察位")
    while True:
        target, _ = wait_ring_identity(camera,lambda frame: select_high_centers(vision,frame))
        if target is None:
            print("[粗加工] 未稳定检测到三个圆心，继续观察（此阶段不识别数字）")
            continue
        scale = C.STAGE2_ROUGH_TEST_RING_PX_PER_MM
        if scale <= 0:
            raise ValueError("粗加工圆环像素比例必须大于0")
        x = C.STAGE2_ROUGH_TEST_RING_X_SIGN*target.dx/scale
        y = C.STAGE2_ROUGH_TEST_RING_Y_SIGN*target.dy/scale
        if not math.isfinite(x) or not math.isfinite(y):
            raise AlignmentError("粗加工纠偏位移无效")
        print(f"[粗加工] 中心圆误差X={x:+.1f}mm Y={y:+.1f}mm，圆心连线角度={getattr(target, 'angle_deg', 0.0):+.2f}度")
        command = combined_correction(x,y,getattr(target, "angle_deg", 0.0))
        if command is None:
            ring_positions = identify_high_positions(camera,vision)
            print(f"[粗加工] 高位纠偏达标，已保存编号→位置槽：{ring_positions}")
            break
        motion.drive(*command, "粗加工XY与车身角度联合纠偏" if C.STAGE2_ROUGH_TEST_ANGLE_ENABLED else "粗加工XY纠偏")
        time.sleep(C.STAGE2_ROUGH_TEST_ALIGN_SETTLE_S)
    order = tuple(C.STAGE2_ROUGH_TEST_PLACE_ORDER)
    if sorted(order) != [1,2,3]: raise ValueError("圆环映射必须包含1/2/3")
    placement = {}
    motion.gripper(C.GRIPPER_OPEN, "开始取料前打开夹爪")
    for index, digit in enumerate(order):
        number = ring_positions[digit]
        nominal = C.STAGE2_ROUGH_TEST_PLACE_POSITIONS[number-1]
        if getattr(C, 'STAGE2_ROUGH_TEST_FIXED_PLACEMENT', False):
            place = nominal  # main两轮粗加工：按编号映射使用固定位置。
        else:
            motion.arm(nominal, f"位置{number}低位观察：实物{C.STAGE2_ROUGH_TEST_RING_DIGITS_BY_POSITION[number-1]}号圆")
            place = measure_place(camera,vision,number,nominal)
        placement[digit] = place
        print(f"高位已确认{digit}号圆：取车载盘{index+1}，放料坐标{place}")
        status.set_phase(f"粗加工：车载盘{index+1}取料放入{digit}号圆")
        pick = C.STAGE2_ROUGH_TEST_CARRIER_PICK[index]
        lift = (pick[0],pick[1],pick[2]+C.STAGE2_ROUGH_TEST_PICK_LIFT_MM)
        motion.arm(lift, "车载盘取料上方")
        motion.arm(pick, f"车载盘{index+1}取料高度")
        motion.gripper(C.GRIPPER_CLOSE, "夹取物料")
        motion.arm(lift, "夹取后原位抬高")
        above = (place[0],place[1],C.STAGE2_ROUGH_TEST_TRANSFER_Z)
        motion.arm(above, "修正放料点上方")
        motion.arm(place, f"{digit}号圆修正位置放料")
        motion.gripper(C.GRIPPER_OPEN, "放下物料")
    for index,number in enumerate(order):
        status.set_phase(f"粗加工：从{number}号圆抓回车载盘{index+1}")
        place = placement[number]
        retrieve = (place[0],place[1],place[2]+C.STAGE2_ROUGH_TEST_RETRIEVE_Z_OFFSET_MM)
        motion.arm(retrieve, f"{number}号圆取回物料")
        motion.gripper(C.GRIPPER_CLOSE, "夹回物料")
        safe = C.STAGE2_ROUGH_TEST_CARRIER_RETURN_SAFE_POSITIONS[index]
        motion.arm(safe, "车载盘放回点上方")
        motion.arm(C.STAGE2_ROUGH_TEST_CARRIER_RETURN_POSITIONS[index], "放回车载盘")
        motion.gripper(C.GRIPPER_OPEN, "松开放回物料")
        motion.arm(safe, "放回后抬起")
    status.mark_complete()
    print("粗加工完成：按任务码顺序放料，并按对应放料点抓回")
