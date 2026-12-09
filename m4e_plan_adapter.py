#!/usr/bin/env python3
"""将已核对的模型动作转换为 m3_widget_gimbal 的 MOP 指令行。

输入为模型动作 JSON，或妙算 /api/plan 的预览响应。调用方通过
checked_actions 提供已经核对过的动作、顺序和语义。起飞和降落使用
接收程序的默认行为，带高度等附加参数的动作需要另行适配。

返回值是供联调使用的指令行。现有接收器会用新指令覆盖待执行的
指令。接入发送端时，每步应等飞控状态确认后再交付下一步。
MOP 的 OK 只表示分发器识别了指令。
"""

import argparse
import json
import sys
from collections.abc import Mapping, Sequence
from typing import Tuple, Union


MOP_LINES = {"T": "TAKEOFF\n", "L": "LANDING\n"}


class PlanAdapterError(ValueError):
    """模型结果与当前 MOP 输入约定不一致。"""


def _unique_fields(pairs):
    fields = {}
    for key, value in pairs:
        if key in fields:
            raise PlanAdapterError(f"JSON 含重复字段 {key!r}。")
        fields[key] = value
    return fields


def _read_object(value):
    if isinstance(value, str):
        try:
            value = json.loads(value, object_pairs_hook=_unique_fields)
        except json.JSONDecodeError as error:
            raise PlanAdapterError("模型结果必须是合法的 JSON。") from error
    if not isinstance(value, Mapping):
        raise PlanAdapterError("模型结果必须是 JSON 对象。")
    return value


def adapt_plan(
    model_output: Union[str, Mapping], *, checked_actions: Sequence
) -> Tuple[str, ...]:
    """返回按模型顺序排列的 MOP 行，校验失败时整条计划报错。"""
    plan = _read_object(model_output)
    if "raw" in plan:
        if plan.get("mode") != "preview":
            raise PlanAdapterError("当前只接受普通预演，条件分支需先单独核对。")
        plan = _read_object(plan["raw"])

    if "p" in plan or "b" in plan:
        raise PlanAdapterError("当前只接受顺序动作计划，条件分支需先单独核对。")
    if set(plan) != {"a"} or not isinstance(plan["a"], list):
        raise PlanAdapterError('动作计划的格式为 {"a":["T"]} 或 {"a":["L"]}。')
    actions = plan["a"]
    if not actions:
        raise PlanAdapterError("模型未给出起飞或降落动作。")
    for action in actions:
        if not isinstance(action, str) or action not in MOP_LINES:
            raise PlanAdapterError(f"当前只适配起飞 T 和降落 L，收到 {action!r}。")
    if len(actions) != len(set(actions)):
        raise PlanAdapterError("一次计划中的起飞或降落动作有重复。")
    if (
        isinstance(checked_actions, (str, bytes))
        or not isinstance(checked_actions, Sequence)
        or list(checked_actions) != actions
    ):
        raise PlanAdapterError("模型的动作和顺序必须与已核对的动作一致。")

    return tuple(MOP_LINES[action] for action in actions)


def main():
    parser = argparse.ArgumentParser(description="离线对齐模型的起飞、降落动作与 M4E MOP 指令。")
    parser.add_argument(
        "--checked-actions", required=True, nargs="+", choices=tuple(MOP_LINES),
        help="按顺序提供已核对的动作标签，例如 T L。模型 JSON 从标准输入读取。",
    )
    args = parser.parse_args()
    try:
        lines = adapt_plan(sys.stdin.read(), checked_actions=args.checked_actions)
    except PlanAdapterError as error:
        print(json.dumps({"error": str(error)}, ensure_ascii=False), file=sys.stderr)
        return 2
    print(json.dumps({"mop_lines": lines}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
