"""二维码任务码的校验、解析与颜色/圆环映射。

任务码格式固定为 ``颜色颜色颜色+位置位置位置+颜色颜色颜色+位置位置位置``。
本模块只描述任务，不接触相机、串口或机械臂，便于状态机和网页共用同一份
解析结果，避免各模块对颜色编号作出不同解释。
"""
from dataclasses import dataclass
import re

import config.settings as C


TASK_PATTERN = re.compile(r"^[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}$")


@dataclass(frozen=True)
class TaskBatch:
    """一批三颗物料的抓取颜色顺序和对应圆环编号。"""

    colors: tuple
    ring_positions: tuple

    @property
    def class_ids(self):
        return tuple(C.TASK_COLOR_TO_CLASS_ID[color] for color in self.colors)

    @property
    def color_names(self):
        return tuple(C.TASK_COLOR_NAMES[color] for color in self.colors)


@dataclass(frozen=True)
class TaskPlan:
    """完整两批任务。cycle_number 使用业务中的 1、2 编号。"""

    code: str
    first: TaskBatch
    second: TaskBatch
    fallback: bool = False

    def batch(self, cycle_number):
        if cycle_number == 1:
            return self.first
        if cycle_number == 2:
            return self.second
        raise ValueError(f"任务只包含两批，收到无效轮次: {cycle_number}")

    @property
    def groups(self):
        return tuple(self.code.split("+"))


def parse_task_code(value, fallback=False):
    """解析并严格校验一个比赛任务码。

    圆环位置组必须各自是 1、2、3 的排列，防止异常二维码让两颗物料放到
    同一个圆环。颜色允许规则范围内的任意三位组合。
    """
    # 兼容二维码生成器加入的换行/制表符和中文全角加号，但不放宽数字范围。
    code = re.sub(r"\s+", "", str(value)).replace("＋", "+")
    if not TASK_PATTERN.fullmatch(code):
        raise ValueError(f"任务码格式错误: {value!r}")
    color_1, rings_1, color_2, rings_2 = (
        tuple(int(char) for char in group) for group in code.split("+")
    )
    for label, positions in (("第一批", rings_1), ("第二批", rings_2)):
        if sorted(positions) != [1, 2, 3]:
            raise ValueError(f"{label}圆环位置必须是1、2、3的排列: {positions}")
    return TaskPlan(
        code=code,
        first=TaskBatch(color_1, rings_1),
        second=TaskBatch(color_2, rings_2),
        fallback=bool(fallback),
    )


def default_task_plan():
    """生成扫码失败时使用的明确回退任务。"""
    return parse_task_code(C.DEFAULT_TASK_CODE, fallback=True)
