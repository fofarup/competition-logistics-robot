"""三种视觉纠偏与原料、粗加工、精加工动作流程。"""
from dataclasses import dataclass
import math
import time

import config.settings as C


class AlignmentError(RuntimeError):
    """视觉纠偏未完成；上层必须立即终止状态机。"""


@dataclass(frozen=True)
class ChassisAlignment:
    """一次闭环纠偏中底盘实际执行并收到回执的累计位移。

    坐标始终是纠偏时车体坐标：右为正、前为正。状态机把该结果交给避障
    导航器，导航器会在离开当前服务区的第一条路线中反向补偿。
    """

    right_mm: int = 0
    forward_mm: int = 0


class RawArcSearch:
    """以观察点为圆心；方向仅由机械臂停稳期间的新观测确认。"""
    def __init__(self):
        self.center = C.STAGE1_RAW_COLOR_OBSERVE[:2]
        self.previous = None
        self.angle = None
        self.direction = 0
        self.votes = []
        self.lost_since = None

    def observe(self, x, y, now):
        cx, cy = self.center
        radius = math.hypot(x-cx,y-cy)
        if abs(radius-C.STAGE1_RAW_SEARCH_RADIUS_MM)>C.STAGE1_RAW_SEARCH_RADIAL_TOLERANCE_MM:
            self.previous=None
            return
        angle=math.atan2(y-cy,x-cx)
        if self.previous is not None:
            old_angle, old_time=self.previous
            delta=math.atan2(math.sin(angle-old_angle),math.cos(angle-old_angle))
            if now-old_time > C.STAGE1_RAW_SEARCH_DIRECTION_MAX_GAP_S:
                self.previous=None
                self.votes=[]
            elif abs(math.degrees(delta))>=C.STAGE1_RAW_SEARCH_DIRECTION_MIN_DEG:
                self.votes.append(1 if delta>0 else -1)
                self.votes=self.votes[-3:]
                if len(self.votes)==3 and abs(sum(self.votes))==3:
                    self.direction=self.votes[0]
                self.previous=(angle,now)
        if self.previous is None:self.previous=(angle,now)
        self.angle=angle
        self.lost_since=None

    def after_motion(self):
        # 不跨机械臂动作比较图像，避免定位误差污染转向判断。
        self.previous=None
        self.votes=[]

    def next_point(self, now):
        if self.lost_since is None:self.lost_since=now
        if not self.direction or self.angle is None:return None
        if now-self.lost_since<C.STAGE1_RAW_SEARCH_LOST_DELAY_S:return None
        self.angle+=self.direction*math.radians(C.STAGE1_RAW_SEARCH_STEP_DEG)
        cx,cy=self.center
        return (round(cx+C.STAGE1_RAW_SEARCH_RADIUS_MM*math.cos(self.angle)),
                round(cy+C.STAGE1_RAW_SEARCH_RADIUS_MM*math.sin(self.angle)))


class AlignmentController:
    def __init__(self, motion, camera, vision):
        self.motion = motion
        self.camera = camera
        self.vision = vision
        self.raw_turn_direction = 0  # 本次任务共用首次确认的转盘方向

    def _align(self, selector, converter, name, stationary_seconds=None):
        """持续闭环纠偏，只有目标进入允许误差范围才返回。

        每一轮都重新取得不同编号的稳定相机帧，不能沿用移动前的旧画面。
        暂时看不到目标不是失败：当前观察窗口结束后继续下一轮搜索。
        本循环没有轮数和总时间上限；串口超时、相机/推理异常会自然向上
        抛出，由 main.py 停止状态机，人工也可以通过 Ctrl+C 中止。
        """
        round_number = 0
        total_right = 0
        total_forward = 0
        while True:
            round_number += 1
            if stationary_seconds is None:
                target, _ = self.vision.wait_for_stable(
                    self.camera, selector, C.ALIGN_OBSERVE_WINDOW_S
                )
            else:
                target, _ = self.vision.wait_for_stationary(
                    self.camera,
                    selector,
                    C.ALIGN_OBSERVE_WINDOW_S,
                    stationary_seconds,
                )
            if target is None:
                print(
                    f"  [{name} r{round_number}] 暂未得到稳定目标，继续观察"
                )
                continue
            right, forward = converter(target)
            residual = math.hypot(right, forward)
            print(
                f"  [{name} r{round_number}] source={target.source} "
                f"dx={target.dx:+.1f}px dy={target.dy:+.1f}px "
                f"右{right:+.1f}mm 前{forward:+.1f}mm "
                f"残差={residual:.1f}mm"
            )
            if residual <= C.ALIGN_TOLERANCE_MM:
                correction = ChassisAlignment(total_right, total_forward)
                print(
                    f"  ✓ {name}完成；累计底盘位移="
                    f"右{correction.right_mm:+d}mm 前{correction.forward_mm:+d}mm"
                )
                return correction
            if residual > C.ALIGN_MAX_STEP_MM:
                scale = C.ALIGN_MAX_STEP_MM / residual
                right *= scale
                forward *= scale
                print(
                    f"  [安全限幅] 单轮纠偏限制为 {C.ALIGN_MAX_STEP_MM:.0f}mm，"
                    f"本轮改为右{right:+.1f} 前{forward:+.1f}mm"
                )
            command_right = round(right)
            command_forward = round(forward)
            self.motion.drive(
                command_right,
                command_forward,
                0,
                f"{name}第{round_number}轮微调",
            )
            # MotionController.drive返回前已经收到0x0011，因此只累计真实完成
            # 的命令；若发送或回执失败，异常会向上抛出且不会伪造补偿量。
            total_right += command_right
            total_forward += command_forward
            time.sleep(C.ALIGN_SETTLE_S)

    def align_raw_material(self):
        """反复检测并纠偏；X/Y误差分别不超过10mm时直接进入后续流程。"""
        total_right = total_forward = 0
        round_number = 0
        while True:
            target, _ = self.vision.wait_for_stationary(
                self.camera, self.vision.select_bottom_material,
                C.ALIGN_OBSERVE_WINDOW_S, C.STAGE1_RAW_STATIONARY_SECONDS,
            )
            if target is None:
                print("[原料区闭环纠偏] 等待物料稳定")
                continue
            right, forward = self.vision.material_to_body(target)
            if not math.isfinite(right) or not math.isfinite(forward):
                raise AlignmentError("底盘纠偏位移无效")
            print(f"[原料区闭环纠偏] X误差{right:+.1f}mm，Y误差{forward:+.1f}mm")
            if (abs(right) <= C.STAGE1_RAW_ALIGN_TOLERANCE_MM
                    and abs(forward) <= C.STAGE1_RAW_ALIGN_TOLERANCE_MM):
                print("[原料区闭环纠偏] XY均在容差内，直接进入后续操作")
                return ChassisAlignment(total_right, total_forward)
            residual = math.hypot(right, forward)
            if residual > C.ALIGN_MAX_STEP_MM:
                scale = C.ALIGN_MAX_STEP_MM / residual
                right *= scale
                forward *= scale
            x, y = round(right), round(forward)
            round_number += 1
            self.motion.drive(x, y, 0, f"原料区第{round_number}轮底盘纠偏")
            # drive等待下位机完成回执后才返回，累计真实完成的位移。
            total_right += x
            total_forward += y
            time.sleep(C.ALIGN_SETTLE_S)
            # 下一轮重新获取连续静止的新帧，不沿用移动前的测量。

    def align_raw_color_arm(self, class_id, color_name):
        while True:
            pose=self._raw_color_slot_attempt(class_id,color_name)
            if pose is not None:
                return pose
            self.motion.arm(C.STAGE1_RAW_COLOR_OBSERVE,f"{color_name}回观察点重新识别")

    def _raw_color_slot_attempt(self, class_id, color_name):
        """观察位判定固定槽位，到位后等待静止；确认转动只前往下一固定点。"""
        selector = lambda frame: self.vision.select_color_material(frame, class_id)
        observe_frame_id = None
        while True:
            observe_frame_id, frame = self.camera.read_latest(after_id=observe_frame_id, with_id=True)
            target = selector(frame) if frame is not None else None
            if target is None:
                print(f"[{color_name}] 观察位等待识别目标，尚未发送预定位动作")
                continue
            dx, dy = self.vision.material_to_arm(target)
            estimated_x = C.STAGE1_RAW_COLOR_OBSERVE[0] + dx
            estimated_y = C.STAGE1_RAW_COLOR_OBSERVE[1] + dy
            ranked = sorted(
                (math.hypot(estimated_x-x, estimated_y-y), name, (x,y))
                for name, (x,y) in C.STAGE1_RAW_SLOT_XY.items()
            )
            if len(ranked) != 3:
                raise ValueError("STAGE1_RAW_SLOT_XY 必须配置三个固定位置")
            if (ranked[0][0] > C.STAGE1_RAW_SLOT_MAX_ERROR_MM or
                    ranked[1][0]-ranked[0][0] < C.STAGE1_RAW_SLOT_MIN_MARGIN_MM):
                print(f"[{color_name}] 槽位不明确，继续观察: {estimated_x:.1f},{estimated_y:.1f}")
                continue
            _, slot, (current_x, current_y) = ranked[0]
            break
        current_x, current_y = round(current_x), round(current_y)
        current_z = C.STAGE1_RAW_COLOR_PICK_Z
        print(f"[{color_name}] 固定预定位 {slot}: {(current_x,current_y,current_z)}")
        self.motion.arm((current_x,current_y,current_z), f"{color_name}固定槽位预定位")
        last_id, _ = self.camera.read_latest(with_id=True)
        cx,cy=C.STAGE1_RAW_COLOR_OBSERVE[:2]
        slots=list(C.STAGE1_RAW_SLOT_XY.items())
        slot_index=min(range(len(slots)),key=lambda i: math.hypot(slots[i][1][0]-current_x,slots[i][1][1]-current_y))
        def advance_slot():
            nonlocal slot_index, current_x, current_y
            direction = self.raw_turn_direction
            current_slot_angle=math.atan2(slots[slot_index][1][1]-cy,slots[slot_index][1][0]-cx)
            expected=current_slot_angle+direction*2*math.pi/3
            slot_index=min(range(len(slots)),key=lambda i: abs(math.atan2(
                math.sin(math.atan2(slots[i][1][1]-cy,slots[i][1][0]-cx)-expected),
                math.cos(math.atan2(slots[i][1][1]-cy,slots[i][1][0]-cx)-expected))))
            name,xy=slots[slot_index]
            current_x,current_y=round(xy[0]),round(xy[1])
            turn="逆时针" if direction>0 else "顺时针"
            self.motion.arm((current_x,current_y,current_z),f"{color_name}{turn}转120度，去{name}等待")

        waiting_for_arrival = False
        anchor = motion_anchor = None
        window_start = time.monotonic()
        last_seen = window_start
        angles = []
        stationary_since = None
        while True:
            fid, frame = self.camera.read_latest(timeout=0.1, after_id=last_id, with_id=True)
            if frame is not None:
                last_id = fid
            target = selector(frame) if frame is not None else None
            now = time.monotonic()
            if target is None:
                # 缺帧和检测不到目标共用连续丢失计时；短暂丢失绝不跳点。
                anchor = motion_anchor = None
                stationary_since = None
                angles = []
                window_start = now
                if now - last_seen > C.STAGE1_RAW_PICK_LOST_TIMEOUT_S:
                    if self.raw_turn_direction == 0:
                        print(f"[{color_name}] 连续丢失目标超过{C.STAGE1_RAW_PICK_LOST_TIMEOUT_S:g}秒，方向未知，回观察点")
                        return None
                    print(f"[{color_name}] 连续丢失目标超过{C.STAGE1_RAW_PICK_LOST_TIMEOUT_S:g}秒，沿已知转向去下一点")
                    advance_slot()
                    waiting_for_arrival = True
                    last_id, _ = self.camera.read_latest(with_id=True)
                    # 到位并丢弃旧画面后重新计时，不把机械臂移动时间算作丢失。
                    last_seen = time.monotonic()
                    window_start = last_seen
                continue
            last_seen = now
            if motion_anchor is None:
                motion_anchor = target
                window_start = now
            dx = C.STAGE1_MATERIAL_IMAGE_X_SIGN * target.dx / C.STAGE1_RAW_FOLLOW_PX_PER_MM_X
            dy = C.STAGE1_MATERIAL_IMAGE_Y_SIGN * target.dy / C.STAGE1_RAW_FOLLOW_PX_PER_MM_Y
            if not math.isfinite(dx + dy):
                raise AlignmentError("视觉坐标无效")
            angle = math.atan2(current_y + dy - cy, current_x + dx - cx)
            tolerance = C.STAGE1_RAW_PICK_STATIONARY_TOLERANCE_PX
            if (anchor is None or abs(target.cx-anchor.cx) > tolerance
                    or abs(target.cy-anchor.cy) > tolerance):
                anchor = target
                stationary_since = now
            if now - stationary_since >= C.STAGE1_RAW_NEXT_SLOT_OBSERVE_S:
                print(f"[{color_name}] 固定点连续静止{C.STAGE1_RAW_NEXT_SLOT_OBSERVE_S:g}秒，直接抓取")
                return (current_x, current_y, current_z)
            angles.append(angle)
            if waiting_for_arrival:
                # 已前往下一点：等目标到达并静止，不因进场运动再次跳点。
                angles = angles[-1:]
                continue
            if now - window_start < C.STAGE1_RAW_NEXT_SLOT_OBSERVE_S:
                continue
            movement = sum(math.atan2(math.sin(v-u), math.cos(v-u))
                           for u, v in zip(angles, angles[1:]))
            pixel_moved = (abs(target.cx-motion_anchor.cx) > tolerance
                           or abs(target.cy-motion_anchor.cy) > tolerance)
            moving = (pixel_moved and len(angles) >= 3
                      and abs(math.degrees(movement)) >= C.STAGE1_RAW_NEXT_SLOT_MIN_ANGLE_DEG)
            if moving:
                if self.raw_turn_direction == 0:
                    self.raw_turn_direction = 1 if movement > 0 else -1
                    print(f"转盘方向已记录：{'逆时针' if movement > 0 else '顺时针'}，后续物料沿用")
                advance_slot()
                waiting_for_arrival = True
                last_id,_=self.camera.read_latest(with_id=True)
                last_seen = time.monotonic()
                anchor = motion_anchor = None
                stationary_since = None
                angles = []
                window_start = last_seen
            else:
                # 有目标但运动证据不足，继续原位观察，不能按超时推断转动。
                motion_anchor = target
                angles = angles[-1:]
                window_start = now

    def align_circle2(self, area_name):
        """粗/精加工都要求三环齐全，并固定使用 circle2。"""
        return self._align(
            self.vision.select_circle2,
            self.vision.ring_to_body,
            f"{area_name} circle2纠偏",
        )

    def align_stack_material(self, area_name):
        """第二轮精加工：用第一层三颗物料中空间居中的一颗纠偏底盘。"""
        return self._align(
            self.vision.select_middle_material,
            self.vision.stack_material_to_body,
            f"{area_name} 中间物料纠偏",
        )


class Workflows:
    def __init__(self, motion, status=None):
        self.motion = motion
        self.status = status

    def move_to_observe(self, label="回观察/纠偏位置"):
        self.motion.arm(C.STAGE1_ARM_OBSERVE, label)

    def move_to_travel(self, label="机械臂运输安全位"):
        self.motion.arm(C.ARM_TRAVEL, label)

    def move_to_raw_color_observe(self, label="原料颜色识别观察位"):
        self.motion.arm(C.STAGE1_RAW_COLOR_OBSERVE, label)

    def pick_aligned_raw_to_carrier(
        self, aligned_pose, cycle_number, item_index, color_code,
        lift_after_place=True, observe_after_place=True, approach_height_mm=0
    ):
        """抓取后直接移动到车载盘实际放料点，不再回颜色观察点。

        不经过原位观察高度、原位安全高度或放料前车载盘上方点。
        放料后仍抬到车载盘安全点，再回颜色观察点。
        """
        carrier_safe = C.STAGE1_CARRIER_SAFE_POSITIONS[item_index - 1]
        carrier_work = C.STAGE1_CARRIER_WORK_POSITIONS[item_index - 1]
        x, y, aligned_z = aligned_pose
        color_name = C.TASK_COLOR_NAMES[color_code]
        if aligned_z != C.STAGE1_RAW_COLOR_PICK_Z:
            self.motion.arm((x, y, C.STAGE1_RAW_COLOR_PICK_Z), f"下探抓取{color_name}")
        self.motion.gripper(C.GRIPPER_CLOSE, f"夹取{color_name}")
        print(f"  .. 抓取闭合回执后保持{C.STAGE1_RAW_GRIP_SETTLE_S:g}秒再收臂")
        time.sleep(C.STAGE1_RAW_GRIP_SETTLE_S)
        if self.status is not None:
            self.status.record_grab(cycle_number, item_index, color_code)
        if approach_height_mm > 0:
            above = (carrier_work[0], carrier_work[1], carrier_work[2]+approach_height_mm)
            self.motion.arm(above, f"车载物料盘{item_index}正上方")
        self.motion.arm(carrier_work, f"直接到车载物料盘{item_index}放料点")
        self.motion.gripper(C.GRIPPER_OPEN, f"放到车载物料盘{item_index}")
        print(f"  .. 松开回执后保持{C.STAGE1_RAW_RELEASE_SETTLE_S:g}秒再离开")
        time.sleep(C.STAGE1_RAW_RELEASE_SETTLE_S)
        if lift_after_place:
            self.motion.arm(carrier_safe, f"车载物料盘{item_index}抬到安全高度")
        if observe_after_place:
            self.move_to_raw_color_observe()

    def raw_grab_three(self):
        """原料区同点抓三次，并依次放入三个不同的车载物料盘。

        任务物料盘保持原示教点不变；移动到车载盘实际放置点之前先到
        对应的 Z=330 安全点，放置后也先抬回安全点再移动。
        """
        print("== 原料区固定位置抓放 ×3 ==")
        carrier_slots = zip(C.STAGE1_CARRIER_SAFE_POSITIONS, C.STAGE1_CARRIER_WORK_POSITIONS)
        for number, (carrier_safe, carrier_work) in enumerate(carrier_slots, 1):
            print(f"-- 原料第{number}颗 --")
            self.motion.arm(C.STAGE1_TASK_TRAY_ABOVE, "任务物料盘上方")
            self.motion.arm(C.STAGE1_TASK_TRAY_PICK, "任务物料盘下探抓取")
            self.motion.gripper(C.GRIPPER_CLOSE, "夹爪闭合")
            self.motion.arm(C.STAGE1_TASK_TRAY_ABOVE, "任务物料盘抬起")
            self.motion.arm(carrier_safe, f"车载物料盘{number}安全上方")
            self.motion.arm(carrier_work, f"车载物料盘{number}下探放料")
            self.motion.gripper(C.GRIPPER_OPEN, f"放到车载物料盘{number}")
            self.motion.arm(carrier_safe, f"车载物料盘{number}抬到安全高度")
            self.move_to_observe()

    @staticmethod
    def process_place_up(x):
        return x, C.PROCESS_Y, C.PROCESS_PLACE_UP_Z

    @staticmethod
    def process_down(x, work_z):
        """生成圆环实际抓放点；work_z 由加工阶段和轮次明确传入。"""
        return x, C.PROCESS_Y, work_z

    @staticmethod
    def process_retrieve_up(x):
        return x, C.PROCESS_Y, C.PROCESS_RETRIEVE_UP_Z

    @staticmethod
    def ring_x(ring_number):
        if ring_number not in (1, 2, 3):
            raise ValueError(f"无效圆环编号: {ring_number}")
        return C.PROCESS_X[ring_number - 1]

    def place_all_on_rings(
        self, area_name, work_z, batch=None, cycle_number=None, final=False
    ):
        """按任务位置从三个车载盘依次夹取，并全部放到指定圆环。"""
        print(f"== {area_name}：先全部放到圆环（实际高度 Z={work_z}）==")
        ring_positions = batch.ring_positions if batch else (1, 2, 3)
        colors = batch.colors if batch else (None, None, None)
        slots = zip(
            ring_positions,
            colors,
            C.STAGE1_CARRIER_SAFE_POSITIONS,
            C.STAGE1_CARRIER_WORK_POSITIONS,
        )
        for number, (ring_number, color_code, carrier_safe, carrier_work) in enumerate(slots, 1):
            x = self.ring_x(ring_number)
            print(f"-- {area_name}第{number}颗 -> 圆环{ring_number}，X={x} --")
            self.motion.arm(carrier_safe, f"车载物料盘{number}安全上方")
            self.motion.arm(carrier_work, f"车载物料盘{number}下探夹取")
            self.motion.gripper(C.GRIPPER_CLOSE, f"从车载物料盘{number}夹取")
            lift_pose = (carrier_work[0], carrier_work[1],
                         carrier_work[2] + C.CARRIER_PICK_LIFT_MM)
            self.motion.arm(lift_pose, f"车载物料盘{number}夹取后原位抬高{C.CARRIER_PICK_LIFT_MM}mm")
            self.motion.arm(self.process_place_up(x), f"圆环{ring_number}放置上方")
            self.motion.arm(
                self.process_down(x, work_z), f"圆环{ring_number}下探到 Z={work_z}"
            )
            self.motion.gripper(C.GRIPPER_OPEN, f"放到圆环{ring_number}")
            if final and self.status is not None:
                self.status.record_placement(
                    cycle_number, number, color_code, ring_number
                )
            self.motion.arm(
                self.process_place_up(x), f"圆环{ring_number}放置后抬到安全高度"
            )

    def retrieve_all_from_rings(self, area_name, work_z, batch=None):
        """三颗全部放完后，再依次夹回各自原来的车载物料盘。"""
        print(f"== {area_name}：全部放完后再全部取回 ==")
        ring_positions = batch.ring_positions if batch else (1, 2, 3)
        slots = zip(
            ring_positions, C.STAGE1_CARRIER_SAFE_POSITIONS, C.STAGE1_CARRIER_WORK_POSITIONS
        )
        for number, (ring_number, carrier_safe, carrier_work) in enumerate(slots, 1):
            x = self.ring_x(ring_number)
            print(f"-- {area_name}从圆环{ring_number}取回第{number}颗，X={x} --")
            self.motion.arm(self.process_retrieve_up(x), f"圆环{ring_number}取回上方")
            self.motion.arm(
                self.process_down(x, work_z), f"圆环{ring_number}下探到 Z={work_z}"
            )
            self.motion.gripper(C.GRIPPER_CLOSE, f"从圆环{ring_number}夹回")
            self.motion.arm(
                self.process_retrieve_up(x), f"圆环{ring_number}取回后抬到安全高度"
            )
            self.motion.arm(carrier_safe, f"车载物料盘{number}安全上方")
            self.motion.arm(carrier_work, f"车载物料盘{number}下探放料")
            self.motion.gripper(C.GRIPPER_OPEN, f"放回车载物料盘{number}")
            self.motion.arm(carrier_safe, f"车载物料盘{number}抬到安全高度")

    def rough_process(self, batch=None, cycle_number=None):
        self.place_all_on_rings(
            "粗加工", C.STAGE2_ROUGH_RING_WORK_Z, batch, cycle_number
        )
        # 按要求不增加固定加工等待，只依赖每条动作自身的完成回执。
        self.retrieve_all_from_rings("粗加工", C.STAGE2_ROUGH_RING_WORK_Z, batch)

    def finish_process(self, cycle_number, batch=None):
        """精加工按轮次选择放置高度，全部放下后不再从圆环取回。"""
        try:
            work_z = C.STAGE3_FINISH_RING_WORK_Z_BY_CYCLE[cycle_number - 1]
        except (IndexError, TypeError):
            raise ValueError(f"无效的精加工轮次: {cycle_number}") from None
        self.place_all_on_rings(
            f"第{cycle_number}轮精加工",
            work_z,
            batch,
            cycle_number,
            final=True,
        )
