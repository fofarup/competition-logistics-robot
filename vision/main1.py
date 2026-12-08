#!/usr/bin/env python3
"""只测试九节点动态避障，不启动相机、YOLO、扫码、机械臂或抓放流程。

测试顺序与 main.py 的避障入口保持一致：等待一键启动 -> 对应启停区固定
进场并等待 0x0011 -> 持续V2 HELLO直到下位机就绪 -> F扫码区 ->
第一轮B原料区(含北侧100mm服务偏移) -> H粗加工区 -> D精加工区 ->
第二轮B原料区 -> H粗加工区 -> D精加工区 -> 返回原启停区。
只做超声波扫描、全向路径规划和底盘行驶，不启动相机、机械臂或抓放；
脚本结束时生成 JSON 报告，发现障碍且完成绕行才判 PASS。
"""
import argparse
from datetime import datetime
import json
import os
import sys
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

import config.map_config as M
import config.settings as C
from src.avoidance import AvoidanceDriver
from src.motion import MotionController
from src.navigation import Heading, Node, Occupancy
from src.protocol import Link, LinkError


TEST_ROUTES = {
    # 最小闭环：启停区 -> F扫码节点 -> 原启停区。
    "short": ("TO_SCAN",),
    # 完整复现正式状态机两轮任务的全部底盘区域切换，但不执行业务动作。
    "full": (
        "TO_SCAN",
        "TO_RAW",
        "TO_ROUGH",
        "TO_FINISH",
        "TO_RAW",
        "TO_ROUGH",
        "TO_FINISH",
    ),
}

ROUTE_NAMES = {
    "TO_SCAN": "扫码区F",
    "TO_RAW": "原料区B",
    "TO_ROUGH": "粗加工区H",
    "TO_FINISH": "精加工区D",
}


def parse_args():
    parser = argparse.ArgumentParser(
        description="new_gc 九节点动态避障实车专项测试"
    )
    parser.add_argument("--port", default=C.SERIAL_PORT)
    parser.add_argument(
        "--route",
        choices=tuple(TEST_ROUTES),
        default="full",
        help=(
            "full=完整执行F→B→H→D→B→H→D后返回（默认）；"
            "short=只到F后返回"
        ),
    )
    parser.add_argument(
        "--skip-start",
        action="store_true",
        help="跳过0x0020等待；必须同时指定 --start-area，仅限受控测试",
    )
    parser.add_argument(
        "--start-area",
        type=int,
        choices=(1, 2),
        help="指定启停区；正常情况下由0x0020帧X值决定",
    )
    parser.add_argument(
        "--min-obstacles",
        type=int,
        default=1,
        help="判定PASS至少需要实际确认的障碍数，默认1；设0只测链路和路线",
    )
    parser.add_argument(
        "--handshake-attempts",
        type=int,
        default=0,
        help="V2握手最大尝试次数；默认0=一直等待下位机就绪",
    )
    parser.add_argument("--trace", action="store_true", help="打印串口原始字节")
    parser.add_argument(
        "--report",
        type=Path,
        default=ROOT / "avoidance_test_report.json",
        help="JSON测试报告路径",
    )
    args = parser.parse_args()
    if args.skip_start and args.start_area is None:
        parser.error("--skip-start 必须同时指定 --start-area 1或2")
    if args.min_obstacles < 0 or args.min_obstacles > C.EXPECTED_OBSTACLES:
        parser.error(
            f"--min-obstacles 必须在0..{C.EXPECTED_OBSTACLES}之间"
        )
    if args.handshake_attempts < 0:
        parser.error("--handshake-attempts 不能小于0")
    return args


def resolve_start_area(link, args):
    if args.skip_start:
        print(f"受控测试：跳过一键启动，使用启停区{args.start_area}")
        return args.start_area
    print("等待一键启动帧 0x0020；按下按钮后底盘将开始移动 ...")
    frame = link.wait_for_start()
    received = getattr(frame, "x", None)
    if args.start_area is not None:
        if received in (1, 2) and received != args.start_area:
            raise ValueError(
                f"按钮上报启停区{received}，与参数{args.start_area}不一致"
            )
        return args.start_area
    if received not in (1, 2):
        print(
            f"!! 启动帧X={received}无效，按配置启停区"
            f"{C.AVOIDANCE_START_AREA}执行"
        )
        return C.AVOIDANCE_START_AREA
    return received


def ensure_serial_is_free(port):
    """拒绝与 main.py/系统服务同时占用串口，避免两套程序交叉发运动帧。"""
    target = Path(port).expanduser().resolve()
    holders = []
    for process_dir in Path("/proc").glob("[0-9]*"):
        try:
            pid = int(process_dir.name)
        except ValueError:
            continue
        if pid == os.getpid():
            continue
        try:
            descriptors = list((process_dir / "fd").iterdir())
        except (FileNotFoundError, PermissionError):
            continue
        for descriptor in descriptors:
            try:
                if descriptor.resolve() == target:
                    holders.append(pid)
                    break
            except (FileNotFoundError, PermissionError, OSError):
                continue
    if holders:
        raise RuntimeError(
            f"串口{port}正被进程{sorted(set(holders))}占用；"
            "请先停止main.py和new-gc.service，禁止并发测试"
        )


def negotiate_with_limit(link, attempts):
    """默认持续握手；显式给正数时用于受控诊断的有限次数测试。"""
    last_error = None
    number = 0
    while attempts == 0 or number < attempts:
        number += 1
        try:
            hello = link.negotiate_v2(timeout=C.V2_HANDSHAKE_TIMEOUT_S)
            print(
                "V2避障握手通过: "
                f"协议={hello.protocol_version}, "
                f"能力版本={hello.capability_version}, "
                f"功能位=0x{hello.feature_mask:08X}"
            )
            return hello
        except LinkError as exc:
            last_error = exc
            if "串口接收线程异常" in str(exc) or (
                attempts > 0 and number == attempts
            ):
                break
            total = "∞" if attempts == 0 else str(attempts)
            print(
                f"  .. V2握手 {number}/{total} 失败: {exc}；"
                f"{C.V2_HANDSHAKE_RETRY_S:g}s后重试"
            )
            time.sleep(C.V2_HANDSHAKE_RETRY_S)
    raise LinkError(f"V2避障握手连续{number}次失败: {last_error}")


def graph_snapshot(driver):
    graph = driver.graph
    return {
        "revision": graph.revision,
        "nodes": {
            Node(index).name: Occupancy(state).name
            for index, state in enumerate(graph.nodes)
        },
        "edges": {
            f"{Node(left).name}-{Node(right).name}": Occupancy(
                graph.edges[index]
            ).name
            for index, (left, right) in enumerate(M.EDGES)
        },
        "confirmed_nodes": sorted(
            Node(value).name for value in driver.ledger.confirmed_nodes
        ),
        "confirmed_edges": sorted(
            f"{Node(M.EDGES[index][0]).name}-{Node(M.EDGES[index][1]).name}"
            for index in driver.ledger.confirmed_edges
        ),
        "confirmed_count": driver.ledger.confirmed_count,
    }


def write_report(path, report):
    path = path.expanduser().resolve()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(f"测试报告: {path}")


def main():
    args = parse_args()
    link = None
    driver = None
    started_at = time.monotonic()
    report = {
        "started_at": datetime.now().astimezone().isoformat(),
        "route": args.route,
        "port": args.port,
        "expected_obstacles": C.EXPECTED_OBSTACLES,
        "planning": {
            "drive": "omnidirectional",
            "xy_yaw_in_one_command": True,
            "max_merged_distance_mm": M.MAX_MERGED_DISTANCE_MM,
            "b_dock_offset_mm": M.B_DOCK_MM,
        },
        "min_obstacles_for_pass": args.min_obstacles,
        "result": "FAIL",
        "phase": "INIT",
    }
    print("=" * 64)
    print(
        "九节点动态避障专项测试：启停区->F扫码->"
        "B原料->H粗加工->D精加工->B原料->H粗加工->D精加工->启停区"
    )
    print("会到达B原料服务位，但不会打开相机、运行机械臂或执行抓放")
    print(
        "全向规划已启用：X/Y/YAW同帧，最长合并"
        f"{M.MAX_MERGED_DISTANCE_MM}mm直线路段，B服务偏移{M.B_DOCK_MM:g}mm"
    )
    print("请先确认机械臂已人工收回安全位置，场地无人，硬件急停可触及。")
    print("障碍应放在道路边上而不是F/B/H/D目标节点，并保留一条绕行路线。")
    print("=" * 64)
    try:
        report["phase"] = "OPEN_SERIAL"
        ensure_serial_is_free(args.port)
        link = Link(args.port, C.SERIAL_BAUDRATE, trace=args.trace)
        print(f"串口已打开: {args.port}")

        report["phase"] = "WAIT_START"
        start_area = resolve_start_area(link, args)
        report["start_area"] = start_area

        motion = MotionController(link)
        driver = AvoidanceDriver(link, motion)

        report["phase"] = "FIXED_ENTRY"
        entry = C.AVOIDANCE_ENTRY_MOVES[start_area]
        print(f"固定进场: 启停区{start_area} move_v{entry}")
        motion.drive(*entry, f"避障专项测试：启停区{start_area}固定进场")

        report["phase"] = "V2_HANDSHAKE"
        driver.capabilities = negotiate_with_limit(
            link, args.handshake_attempts
        )
        driver.activate_after_entry(start_area)

        report["phase"] = "NAVIGATION"
        visited = []
        visits = {key: 0 for key in ROUTE_NAMES}
        for key in TEST_ROUTES[args.route]:
            visits[key] += 1
            node, heading = driver.target(key)
            if key == "TO_SCAN":
                step_label = ROUTE_NAMES[key]
            else:
                step_label = f"第{visits[key]}轮{ROUTE_NAMES[key]}"
            print(
                f"\n--- 专项测试目标 {step_label}: "
                f"{node.name}/{heading.name} ---"
            )
            driver.drive_to(node, heading, f"专项测试 {step_label}")
            visited.append(key)

        node, heading = driver.target("RETURN_START")
        print(f"\n--- 返回道路中心 {node.name}/{heading.name} ---")
        driver.drive_to(node, heading, "专项测试返回启停区道路中心")
        driver.return_to_parking()
        visited.append("RETURN_START")
        report["visited_targets"] = visited
        report["phase"] = "EVALUATE"
        report["map"] = graph_snapshot(driver)
        confirmed = driver.ledger.confirmed_count
        if confirmed >= args.min_obstacles:
            report["result"] = "PASS"
            print(
                f"\nPASS：完成避障路线并返回，确认障碍{confirmed}个，"
                f"达到要求{args.min_obstacles}个。"
            )
            return_code = 0
        else:
            report["result"] = "INCONCLUSIVE"
            print(
                f"\n结果不充分：路线完成，但只确认障碍{confirmed}个，"
                f"少于要求{args.min_obstacles}个。请正确摆放实体障碍后重测。"
            )
            return_code = 2
        report["phase"] = "DONE"
        return return_code
    except KeyboardInterrupt:
        report["result"] = "ABORTED"
        report["error"] = "用户中止"
        print("\n!! 用户中止。立即按硬件急停确认底盘已经停止。", file=sys.stderr)
        return 130
    except (LinkError, OSError, RuntimeError, ValueError) as exc:
        report["result"] = "FAIL"
        report["error"] = str(exc)
        print(f"\nFAIL：避障专项测试停止: {exc}", file=sys.stderr)
        print("请保持现场不动并确认硬件急停，禁止把通信失败当成道路畅通。")
        return 1
    finally:
        if driver is not None:
            try:
                report["map"] = graph_snapshot(driver)
                if driver.navigator is not None:
                    report["final_pose"] = {
                        "node": driver.navigator.current_node.name,
                        "heading": driver.navigator.heading.name,
                    }
            except Exception as exc:
                report["snapshot_error"] = str(exc)
        report["elapsed_s"] = round(time.monotonic() - started_at, 3)
        report["finished_at"] = datetime.now().astimezone().isoformat()
        try:
            write_report(args.report, report)
        except OSError as exc:
            print(f"!! 测试报告写入失败: {exc}", file=sys.stderr)
        if link is not None:
            link.close()


if __name__ == "__main__":
    raise SystemExit(main())
