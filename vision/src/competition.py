"""固定路线比赛编排；复用专项模块，不修改三个测试入口。"""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import math
import time
import config.settings as C
import config.map_config as M
from src.navigation import Heading, map_to_body, turn_yaw_deg
from src import rough_carrier_test as rough, finish_stack_test as finish
from src.workflows import AlignmentController, Workflows, AlignmentError


def isolated_rough(settings):
    spec=importlib.util.spec_from_file_location('_competition_rough',rough.__file__)
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.C=settings
    return module


def settings_copy(**updates):
    values={k:getattr(C,k) for k in dir(C) if not k.startswith('__')}
    values.update(updates)
    return SimpleNamespace(**values)


class ServiceMotion:
    def __init__(self,motion):
        self.base=motion; self.x=0; self.y=0
    def __getattr__(self,name): return getattr(self.base,name)
    def drive(self,x,y,z,label=''):
        if z!=0: raise ValueError('完整固定路线使用XY纠偏，禁止未登记的视觉转角')
        self.base.drive(x,y,z,label);self.x+=x;self.y+=y



class SettledGripperMotion:
    # 只用于main粗加工与精加工；原料抓放已有独立等待。
    def __init__(self, base): self.base=base
    def __getattr__(self, name): return getattr(self.base,name)
    def gripper(self, xyz, label=''):
        self.base.gripper(xyz,label)
        if tuple(xyz)==tuple(C.GRIPPER_CLOSE):
            delay=C.STAGE1_RAW_GRIP_SETTLE_S
        elif tuple(xyz)==tuple(C.GRIPPER_OPEN):
            delay=C.STAGE1_RAW_RELEASE_SETTLE_S
        else:return
        print(f'  .. {label}回执后保持{delay:g}秒',flush=True)
        time.sleep(delay)


class StatusProxy:
    def __init__(self,status):self.status=status
    def __getattr__(self,name):return getattr(self.status,name)
    def mark_complete(self):pass


class Competition:
    def __init__(self,link,motion,alignment,workflows,scanner=None,display=None,status=None,skip_start=False,avoidance=None):
        self.link=link;self.motion=motion;self.scanner=scanner;self.display=display;self.status=status
        self.camera=alignment.camera;self.vision=alignment.vision
        self.service=ServiceMotion(motion)
        self.alignment=AlignmentController(self.service,self.camera,self.vision)
        self.workflows=Workflows(self.service,status)
        self.node=None;self.heading=Heading.WEST;self.docked=False
        self.first_color_ring={}
        self.arm_started=False

    def prepare_vision_camera(self, area_name):
        """在驶向视觉作业区前确认下置相机连续输出新画面。"""
        self.camera.wait_ready(
            C.CAMERA_WARMUP_TIMEOUT_S,
            C.CAMERA_WARMUP_FRAMES,
        )
        print(f'{area_name}下置相机已提前预热{C.CAMERA_WARMUP_FRAMES}帧')

    def transit(self,path,heading,prepare_arm=None):
        # 先验证全路径，再发任何动作。相邻同向边合并，拐角仍保留。
        runs=[];node=self.node
        for target in path:
            if target==node:continue
            if (node,target) not in M.EDGES and (target,node) not in M.EDGES:
                raise ValueError('固定路线只能沿相邻道路节点行驶')
            east=(target%3-node%3)*M.EDGE_LENGTH_MM
            north=(node//3-target//3)*M.EDGE_LENGTH_MM
            direction=(int(east>0)-int(east<0),int(north>0)-int(north<0))
            if runs and runs[-1][3]==direction:
                runs[-1][0]+=east;runs[-1][1]+=north;runs[-1][2]=target
            else:runs.append([east,north,target,direction])
            node=target
        if not runs:
            raise ValueError('区域转移需要实际路线，不发送独立转向')
        def drive_route():
            # 用户要求：保留视觉纠偏后的车身位置，离场不补偿。
            self.service.x=self.service.y=0
            exit_dock=0
            if self.docked:
                if self.node!=1 or self.heading!=Heading.NORTH:
                    raise ValueError('原料偏移只能从B点朝北退出')
                first_x,first_y=map_to_body(runs[0][0],runs[0][1],self.heading)
                if first_x==0 and first_y<0:
                    exit_dock=M.B_DOCK_MM
                else:
                    self.motion.drive(0,-M.B_DOCK_MM,0,'退出原料盘100mm，回道路中心')
                    self.docked=False
            for i,(east,north,target,direction) in enumerate(runs):
                x,y=map_to_body(east,north,self.heading)
                if i==0 and exit_dock:y-=exit_dock
                last=i==len(runs)-1
                yaw=turn_yaw_deg(self.heading,heading) if last else 0
                self.motion.drive(x,y,yaw,f'固定路线节点{self.node}→{target}，平移转向合并')
                self.node=target
                if i==0 and exit_dock:self.docked=False
                if last:self.heading=Heading(heading)
            if self.node==1:
                if self.heading!=Heading.NORTH:raise ValueError('原料服务方向必须朝北')
                # 到B的横向道路与靠近物料盘方向垂直，不能合并为斜线。
                self.motion.drive(0,M.B_DOCK_MM,0,'B点仅沿前方靠近物料盘100mm')
                self.docked=True

        if self.arm_started or prepare_arm is not None:
            self.motion.run_parallel(
                drive_route,
                lambda:self.motion.arm(prepare_arm if prepare_arm is not None else C.ARM_TRAVEL,'行驶中预摆下一站观察位' if prepare_arm is not None else '区域转移收臂'),
                '区域转移：底盘逐段前进，机械臂提前准备，到站等待两者',
            )
        else:
            drive_route()

    def raw(self,batch,cycle):
        self.arm_started=True
        self.workflows.move_to_observe('原料区底盘纠偏观察位')
        self.alignment.align_raw_material()
        self.workflows.move_to_raw_color_observe('原料颜色抓取观察位')
        for i,(color,cls,name) in enumerate(zip(batch.colors,batch.class_ids,batch.color_names),1):
            pose=self.alignment.align_raw_color_arm(cls,name)
            self.workflows.pick_aligned_raw_to_carrier(pose,cycle,i,color,lift_after_place=i==3,
                approach_height_mm=C.STAGE1_CARRIER_APPROACH_HEIGHT_MM,observe_after_place=i<3)

    def rough(self,batch):
        module=isolated_rough(settings_copy(STAGE2_ROUGH_TEST_PLACE_ORDER=batch.ring_positions,
                                          STAGE2_ROUGH_TEST_ANGLE_ENABLED=False,
                                          STAGE2_ROUGH_TEST_FIXED_PLACEMENT=True))
        module.execute(SettledGripperMotion(self.service),self.camera,self.vision,StatusProxy(self.status))

    def finish(self,batch,cycle):
        motion=SettledGripperMotion(self.motion)
        motion.arm(C.STAGE3_FINISH_TEST_OBSERVE,'暂存区高位观察')
        if cycle==1:
            values={k.replace('STAGE3_FINISH_TEST_','STAGE2_ROUGH_TEST_'):getattr(C,k)
                    for k in dir(C) if k.startswith('STAGE3_FINISH_TEST_')}
            values['STAGE2_ROUGH_TEST_ANGLE_ENABLED']=False
            helper=isolated_rough(settings_copy(**values))
        while True:
            if cycle==1:
                target,_=helper.wait_ring_identity(self.camera,lambda f:helper.select_high_centers(self.vision,f))
            else:target=finish.wait_stack_colors(self.camera,self.vision,batch.colors)
            if target is None:continue
            if cycle==1:
                scale=C.STAGE3_FINISH_TEST_RING_PX_PER_MM
                x=C.STAGE3_FINISH_TEST_RING_X_SIGN*target.dx/scale
                y=C.STAGE3_FINISH_TEST_RING_Y_SIGN*target.dy/scale
                align_label='暂存区中间圆心XY纠偏并识别'
            else:
                # 第二轮精加工：第一层物料已压住三个圆环，改用中间物料对中，
                # 换算用暂存区物料标定，不再依赖圆心。
                scale=C.STAGE3_STACK_MATERIAL_PX_PER_MM
                x=C.STAGE3_STACK_MATERIAL_IMAGE_X_SIGN*target.dx/scale
                y=C.STAGE3_STACK_MATERIAL_IMAGE_Y_SIGN*target.dy/scale
                align_label='暂存区中间物料XY纠偏并识别'
            if not all(math.isfinite(v) for v in (x,y)):raise AlignmentError('暂存对中目标无效')
            if abs(x)<C.STAGE3_FINISH_TEST_ALIGN_TOLERANCE_MM and abs(y)<C.STAGE3_FINISH_TEST_ALIGN_TOLERANCE_MM:
                if cycle==2 and target.color_positions is None:continue
                mapping=helper.identify_high_positions(self.camera,self.vision) if cycle==1 else target.color_positions
                break
            distance=math.hypot(x,y);ratio=min(1,C.STAGE3_FINISH_TEST_ALIGN_MAX_STEP_MM/max(distance,1e-9))
            dx,dy=round(x*ratio),round(y*ratio)
            if not dx and not dy:continue
            self.service.drive(dx,dy,0,align_label)
        motion.gripper(C.GRIPPER_OPEN,'取料前开爪')
        for i,color in enumerate(batch.colors):
            ring=batch.ring_positions[i] if cycle==1 else self.first_color_ring[color]
            slot=mapping[ring if cycle==1 else color]
            base=C.STAGE3_FINISH_TEST_PLACE_POSITIONS[slot-1]
            nominal=(base[0],base[1],C.STAGE3_FINISH_TEST_PLACE_Z_BY_CYCLE[cycle-1])
            place=nominal  # 两轮精加工均使用固定槽位坐标，不下探精测。
            pick=C.STAGE3_FINISH_TEST_CARRIER_PICK[i]
            lift=(pick[0],pick[1],pick[2]+C.STAGE3_FINISH_TEST_PICK_LIFT_MM)
            motion.arm(lift,'车载盘取料上方');motion.arm(pick,'车载盘取料')
            motion.gripper(C.GRIPPER_CLOSE,'夹取物料');motion.arm(lift,'夹取后抬高')
            motion.arm((place[0],place[1],C.STAGE3_FINISH_TEST_TRANSFER_Z),'修正放料点上方')
            motion.arm(place,'垂直下放');motion.gripper(C.GRIPPER_OPEN,'完成放料')
            if cycle==1:self.first_color_ring[color]=ring
            # 第二轮暂存按第一层同色位置，第四组仅控制第二轮粗加工位置。
            self.status.record_placement(cycle,i+1,color,ring) if cycle==1 else self.status.record_stack_placement(i+1,color,ring)

        motion.arm((place[0],place[1],C.STAGE3_FINISH_TEST_TRANSFER_Z),"离开暂存区前垂直抬起")

    def run(self):
        self.status.set_phase('等待一键启动0x0020，X=1/C或2/I')
        frame=self.link.wait_for_start();area=frame.x
        if area not in (1,2):raise ValueError(f'无效启停区{area}，需要启动帧X=1或2')
        self.motion.drive(*C.AVOIDANCE_ENTRY_MOVES[area],'启停区固定进场，无避障')
        self.node=M.START_AREA_NODES[area]
        self.status.set_phase("已出启停区，提前打开扫码摄像头")
        try:
            self.scanner.prepare()
        except (OSError,RuntimeError,ValueError) as exc:
            print(f"扫码相机提前打开失败，到扫码区重试：{exc}")
        self.transit([5],Heading.SOUTH)
        while True:
            task=self.scanner.scan()
            if not task.fallback:break
            self.status.set_phase('未读到有效二维码，继续扫码，不执行默认任务')
        if any(len(set(b.colors))!=3 for b in (task.first,task.second)) or set(task.first.colors)!=set(task.second.colors):
            raise ValueError('同色码垛需要两批各三种不同颜色且颜色集合一致')
        self.status.set_task(task)
        if self.display:
            try:self.display.show()
            except Exception as exc:print('显示失败',exc)
        for cycle in (1,2):
            batch=task.batch(cycle)
            self.status.set_phase(f'第{cycle}批：原料区')
            self.prepare_vision_camera(f'第{cycle}批原料区')
            self.transit([2,1] if cycle==1 else [0,1],Heading.NORTH,C.STAGE1_ARM_OBSERVE)
            self.raw(batch,cycle)
            self.prepare_vision_camera(f'第{cycle}批粗加工区')
            self.transit([4,7],Heading.SOUTH,C.STAGE2_ROUGH_TEST_OBSERVE)
            self.rough(batch)
            self.prepare_vision_camera(f'第{cycle}批精加工区')
            self.transit([6,3],Heading.WEST,C.STAGE3_FINISH_TEST_OBSERVE)
            self.finish(batch,cycle)
        self.transit([4,5,M.START_AREA_NODES[area]],Heading.WEST)
        self.motion.drive(*tuple(-v for v in C.AVOIDANCE_ENTRY_MOVES[area]),'退回原启停区')
        self.status.mark_complete()
        return True
