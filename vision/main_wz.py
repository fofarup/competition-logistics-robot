#!/usr/bin/env python3
# 两轮比赛路线；不打开相机，不执行机械臂或夹爪动作。
import argparse,os,subprocess
from pathlib import Path
from types import SimpleNamespace
import config.settings as C
import config.map_config as M
from src.navigation import Heading,map_to_body,turn_yaw_deg
from src.motion import MotionController
from src.protocol import Link,LinkError

class Route:
    def __init__(self,motion):
        self.motion=motion
        self.node=None
        self.heading=Heading.WEST
        self.docked=False
        self.service=SimpleNamespace(x=0,y=0)
    def transit(self, path, heading):
        runs = []
        node = self.node
        for target in path:
            if target == node:
                continue
            if (node, target) not in M.EDGES and (target, node) not in M.EDGES:
                raise ValueError('固定路线只能沿相邻道路节点行驶')
            east = (target % 3 - node % 3) * M.EDGE_LENGTH_MM
            north = (node // 3 - target // 3) * M.EDGE_LENGTH_MM
            direction = (int(east > 0) - int(east < 0), int(north > 0) - int(north < 0))
            if runs and runs[-1][3] == direction:
                runs[-1][0] += east
                runs[-1][1] += north
                runs[-1][2] = target
            else:
                runs.append([east, north, target, direction])
            node = target
        if not runs:
            raise ValueError('区域转移需要实际路线，不发送独立转向')

        def drive_route():
            self.service.x = self.service.y = 0
            exit_dock = 0
            if self.docked:
                if self.node != 1 or self.heading != Heading.NORTH:
                    raise ValueError('原料偏移只能从B点朝北退出')
                first_x, first_y = map_to_body(runs[0][0], runs[0][1], self.heading)
                if first_x == 0 and first_y < 0:
                    exit_dock = M.B_DOCK_MM
                else:
                    self.motion.drive(0, -M.B_DOCK_MM, 0, '退出原料盘100mm，回道路中心')
                    self.docked = False
            for i, (east, north, target, direction) in enumerate(runs):
                x, y = map_to_body(east, north, self.heading)
                if i == 0 and exit_dock:
                    y -= exit_dock
                last = i == len(runs) - 1
                yaw = turn_yaw_deg(self.heading, heading) if last else 0
                self.motion.drive(x, y, yaw, f'固定路线节点{self.node}→{target}，平移转向合并')
                self.node = target
                if i == 0 and exit_dock:
                    self.docked = False
                if last:
                    self.heading = Heading(heading)
            if self.node == 1:
                if self.heading != Heading.NORTH:
                    raise ValueError('原料服务方向必须朝北')
                self.motion.drive(0, M.B_DOCK_MM, 0, 'B点仅沿前方靠近物料盘100mm')
                self.docked = True
        drive_route()

    def run(self,area):
        if area not in M.START_AREA_NODES:raise ValueError('启动区必须为1/C或2/I')
        self.motion.drive(*C.AVOIDANCE_ENTRY_MOVES[area],'驶出启停区')
        self.node=M.START_AREA_NODES[area]
        print('前往F扫码点，仅经过不扫码',flush=True)
        self.transit([5],Heading.SOUTH)
        for cycle in (1,2):
            print(f'第{cycle}轮：原料B',flush=True)
            self.transit([2,1] if cycle==1 else [0,1],Heading.NORTH)
            print(f'第{cycle}轮：粗加工H',flush=True)
            self.transit([4,7],Heading.SOUTH)
            print(f'第{cycle}轮：精加工D',flush=True)
            self.transit([6,3],Heading.WEST)
        self.transit([4,5,M.START_AREA_NODES[area]],Heading.WEST)
        self.motion.drive(*tuple(-v for v in C.AVOIDANCE_ENTRY_MOVES[area]),'退回原启停区')
        print('两轮底盘跑图完成',flush=True)

class Preview:
    def drive(self,x,y,z,label=''):
        print(f'move_v({x}, {y}, {z}) {label}',flush=True)

def check_available(port):
    for cmd in [('systemctl','--user','is-active','new-gc-main.service'),('systemctl','is-active','new-gc.service')]:
        result=subprocess.run(cmd,capture_output=True,text=True,timeout=3)
        if result.stdout.strip() in {'active','activating','reloading'}:
            raise RuntimeError('先停止自启动服务：'+' '.join(cmd[:-2]+('stop',cmd[-1])))
    target=Path(port).resolve()
    for proc in Path('/proc').glob('[0-9]*'):
        if int(proc.name)==os.getpid():continue
        try:
            for fd in (proc/'fd').iterdir():
                if fd.resolve()==target:raise RuntimeError(f'串口被进程{proc.name}占用，请先退出其他上位机')
        except (FileNotFoundError,PermissionError):pass

def main():
    parser=argparse.ArgumentParser(description='比赛两轮纯底盘跑图，默认等待下位机启动键')
    parser.add_argument('--port',default=C.SERIAL_PORT)
    parser.add_argument('--dry-run',action='store_true',help='仅打印路线，不连接硬件')
    parser.add_argument('--area',type=int,choices=(1,2),default=1,help='仅预览起点，实车由启动帧决定')
    args=parser.parse_args()
    if args.dry_run:
        Route(Preview()).run(args.area)
        return 0
    link=None
    try:
        check_available(args.port)
        link=Link(args.port,C.SERIAL_BAUDRATE,trace=True)
        print('等待0x0020一键启动：X=1/C或2/I',flush=True)
        Route(MotionController(link)).run(link.wait_for_start().x)
        return 0
    except KeyboardInterrupt:
        print('上位机退出；已下发底盘动作不保证停止，请使用实车停止控制',flush=True)
        return 130
    except (LinkError,OSError,RuntimeError,ValueError,subprocess.SubprocessError) as exc:
        print(f'跑图停止：{exc}',flush=True)
        return 1
    finally:
        if link is not None:link.close()

if __name__=='__main__':raise SystemExit(main())
