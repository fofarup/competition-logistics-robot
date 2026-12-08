import main_objects


class FakeAlignment:
    def __init__(self):
        self.calls = []

    def align_raw_color_arm(self, class_id, color_name):
        self.calls.append((class_id, color_name))
        return (len(self.calls), 370, 290)


class FakeWorkflows:
    def __init__(self):
        self.calls = []

    def move_to_raw_color_observe(self, label):
        self.calls.append(("observe", label))

    def pick_aligned_raw_to_carrier(
        self, pose, cycle_number, item_index, color_code
    ):
        self.calls.append(
            ("pick", pose, cycle_number, item_index, color_code)
        )


def test_grab_three_uses_task_color_order_and_three_carrier_slots():
    task = main_objects.build_test_task("156")
    alignment = FakeAlignment()
    workflows = FakeWorkflows()

    main_objects.grab_three(task.first, alignment, workflows)

    assert alignment.calls == [(1, "红色"), (6, "黑色"), (5, "浅蓝色")]
    assert workflows.calls == [
        ("observe", "三物料颜色抓取观察位"),
        ("pick", (1, 370, 290), 1, 1, 1),
        ("pick", (2, 370, 290), 1, 2, 5),
        ("pick", (3, 370, 290), 1, 3, 6),
    ]
