"""Interpret model-selected action labels for the local voice preview."""
import json
import re


ACTIONS = {
    "Q": "检查航线",
    "N": "前往",
    "P": "拍照",
    "R": "返航",
    "T": "起飞",
    "L": "降落",
}

PROMPT = """把用户巡检指令转换为动作标签。Q=只核对航线是否可行，N=前往，P=拍照或留特写，R=返航或回起飞点，T=起飞，L=降落。只选用户正面要求的动作，按顺序输出。删除禁止和已完成的动作，不用别的动作替代。导航可处理起飞，严禁自动补充起飞、降落及返航。如果只询问能否到达，返回Q。无法确定则输出空数组。
直接指令的动作写入a。有分支时，a是可达时的动作，b是不可达时的动作，保留每个分支里明确说的返航等动作。
三号机到B点，到了先别拍照→{"a":["N"]}
三号机已经到B点并悬停，给我留张机头特写→{"a":["P"]}
只看看去B点的航线通不通，先别过去→{"a":["Q"]}
原话：三号机先看看能不能到B点；可达：去B点拍摄后返航；不可达：直接回起飞点→{"a":["N","P","R"],"b":["R"]}"""

ARRIVAL_PROMPT = """
如果有前置指令，p是条件判断前明确要求的动作，a是实际到达后要做的动作，b是确认无法到达时要做的动作。嗯、呃等语气词不算动作。
前置：三号机前往B点；到达后：拍照；无法到达时：直接返航→{"p":["N"],"a":["P"],"b":["R"]}"""

BRANCH = re.compile(
    r"(?:如果|若|要是)\s*(?:"
    r"(?P<no>不可以(?:飞?到达?|去)?|不能(?:飞?到达?|去)?|不可达|无法(?:飞?到达?|前往)|"
    r"到达?不了|飞不到|没(?:有|能)?到达|到达失败|没(?:有)?可行路线)"
    r"|(?P<yes>可以(?:飞?到达?|去)?|能(?:飞?到达?|去)|可达|有可行路线|到达成功|到达?了)"
    r")(?:的话)?"
)
ARRIVAL_CONDITION = re.compile(r"到|飞不到")
CONDITION_MARKER = re.compile(r"如果|要是|若(?=可|不|能|无|有|没|到|路|电|风)")
AIRCRAFT = re.compile(r"(?:[0-9]+|[一二两三四五六七八九十]+)\s*号\s*(?:无人)?机")
TARGET = re.compile(r"[A-Z]\s*点|target_[a-z0-9]+|飞机(?:前部|头部|尾部)|机鼻|机头|机尾|椅子|沙发", re.I)
MOVE = re.compile(r"前往|去往|飞向|飞到|到达|过去|前去|到|去")
ROUTE_QUESTION = re.compile(r"能(?:不能|否)(?:飞)?(?:到|去|前往)|可不可以(?:飞)?到|路线通不通|航线可行吗")
EVIDENCE = {
    "Q": re.compile(r"预演|航线|路线|能(?:不能|否)(?:飞)?(?:到|去)|可不可以(?:飞)?到|能否前往"),
    "N": MOVE,
    "P": re.compile(r"拍(?:照|摄|完照|一张|张)?|特写|照片|图像"),
    "R": re.compile(r"返航|返回|回(?:到)?(?:起飞点|基地)|回去"),
    "T": re.compile(r"起飞(?!点|位置|高度|参数|条件)"),
    "L": re.compile(r"降落(?!点|位置|高度|参数|条件)"),
}
EXPLICIT = {
    "P": re.compile(r"拍照(?!点|位置)|拍摄(?!点|位置|角度)|拍完照|拍张|拍一张|留.{0,10}特写"),
    "R": EVIDENCE["R"],
    "T": EVIDENCE["T"],
    "L": EVIDENCE["L"],
}
NEGATIVE = re.compile(r"(?:别|不要|不用|不必|不需要|无需|禁止|不)(?:再|先|去|执行|进行)?$")
ARRIVED = re.compile(r"(?:已经|已)(?:飞)?到(?:达)?|已在|已经在")
PHOTO_DONE = re.compile(r"拍照成功|拍摄成功|照片已保存|已经拍完|已拍好|已拍照")
CLAUSE = re.compile(r"[，。！？、,;；\n]")
ORDER_CHECKS = (
    ("N", "P", re.compile(r"(?:到点|到达|到了)[^。！？]{0,8}(?:后|再|才)拍")),
    ("P", "R", re.compile(r"拍(?:摄)?完[^。！？]{0,10}(?:返航|回(?:到)?(?:起飞点|基地))")),
)


def request_plan(text):
    matches = list(BRANCH.finditer(text))
    branches = {
        match.lastgroup: text[match.end():matches[index + 1].start() if index + 1 < len(matches) else len(text)]
        for index, match in enumerate(matches)
    }
    action_list = {"type": "array", "items": {"enum": list(ACTIONS)}, "maxItems": 5}
    keys = ["a", "b"] if branches else ["a"]
    prompt = PROMPT
    source = text
    if branches:
        leading = text[:matches[0].start()]
        has_arrival_condition = any(ARRIVAL_CONDITION.search(match.group()) for match in matches)
        if has_arrival_condition and target_name(leading) and user_supported("N", leading):
            branches["lead"] = leading
            keys.insert(0, "p")
            prompt += ARRIVAL_PROMPT
            source = f"前置：{leading}\n到达后：{branches.get('yes', '')}\n无法到达时：{branches.get('no', '')}"
        else:
            source = f"原话：{leading}\n可达：{branches.get('yes', '')}\n不可达：{branches.get('no', '')}"
    schema = {"type": "object", "properties": {key: action_list for key in keys},
              "required": keys, "additionalProperties": False}
    payload = {
        "messages": [{"role": "system", "content": prompt}, {"role": "user", "content": source}],
        "temperature": 0,
        "max_tokens": 64,
        "response_format": {"type": "json_object", "schema": schema},
    }
    return payload, branches


def uses_action(pattern, text):
    return any(not NEGATIVE.search(text[:match.start()].rstrip()) for match in pattern.finditer(text))


def user_supported(action, text):
    if action == "N":
        found = ARRIVED.search(text)
        if found:
            text = text[found.end():]
            # Skip the already reached location before checking for a new movement request.
            text = CLAUSE.split(text, maxsplit=1)[-1] if CLAUSE.search(text) else ""
        if not uses_action(EVIDENCE[action], text):
            return False
        return not ROUTE_QUESTION.search(text) or bool(re.search(r"(?:然后|再|就)(?:前往|飞到|去往|过去)", text))
    if action == "P":
        if re.search(r"(?:别|不要|不用|不必|不需要|禁止|不)(?:再|先)?拍", text):
            return False
        ended = PHOTO_DONE.search(text)
        if ended:
            text = text[ended.end():]
    return uses_action(EVIDENCE[action], text)


def check_actions(actions, text):
    accepted = []
    rejected = []
    for action in actions:
        (accepted if action not in accepted and user_supported(action, text) else rejected).append(action)
    missing = [
        label for label, pattern in EXPLICIT.items()
        if label not in accepted and uses_action(pattern, text) and user_supported(label, text)
    ]
    return accepted, rejected, missing


def action_text(code, target):
    if code == "Q" and target:
        return f"检查前往{target}的航线"
    if code == "N" and target:
        return f"前往{target}"
    return ACTIONS[code]


def target_name(text):
    for movement in MOVE.finditer(text):
        match = TARGET.search(text, movement.end())
        if match and match.start() - movement.end() <= 5:
            return match[0]
    match = TARGET.search(text)
    return match[0] if match else None


def render_plan(raw, text, branches):
    after_arrival = "lead" in branches
    try:
        model_plan = json.loads(raw)
        required = {"a", "b"} if branches else {"a"}
        if after_arrival:
            required.add("p")
        if not isinstance(model_plan, dict) or set(model_plan) != required:
            raise ValueError("wrong keys")
        for values in model_plan.values():
            if not isinstance(values, list) or len(values) > 5 or any(not isinstance(v, str) or v not in ACTIONS for v in values):
                raise ValueError("unknown labels")
    except (TypeError, ValueError):
        return "模型输出格式异常。", "请重新表述本次指令。"

    branch_count = sum(key in branches for key in ("yes", "no"))
    if len(CONDITION_MARKER.findall(text)) > branch_count:
        return "发现模型预演无法明确核对的条件。", "请说明每个航线条件下要做的动作。"

    if after_arrival:
        applicable = [
            ("p", branches["lead"], "先"),
            ("a", branches.get("yes", ""), "到达后"),
            ("b", branches.get("no", ""), "无法到达时"),
        ]
    elif branches:
        applicable = [("a", branches.get("yes", ""), "可达时"), ("b", branches.get("no", ""), "不可达时")]
    else:
        applicable = [("a", text, "")]
    lines, selected, rejected, missing = [], [], [], []
    target = target_name(text)
    for key, phrase, label in applicable:
        accepted, blocked, omitted = check_actions(model_plan[key], phrase)
        if key == "p" and "N" not in accepted:
            return "模型遗漏前往目标的动作。", "请核对前置动作后重新预演。"
        for first, second, restriction in ORDER_CHECKS:
            if first in accepted and second in accepted and restriction.search(phrase):
                if accepted.index(first) > accepted.index(second):
                    return "模型选择的顺序与原话冲突。", "请核对到点、拍照和返航的先后顺序。"
        selected.extend(accepted)
        rejected.extend(blocked)
        missing.extend(omitted)
        actions = [action_text(code, target) for code in accepted]
        if label or actions:
            lines.append((label + " " if label else "") + (" → ".join(actions) if actions else "无后续动作"))
    if branches or any(action in ("N", "Q") for action in selected):
        if target is None:
            return "需要核对目标。", "请补充要前往或检查的地图目标名称。"
    if missing:
        names = "、".join(ACTIONS[action] for action in dict.fromkeys(missing))
        return f"模型遗漏明确动作「{names}」。", "请核对原句后重新预演。"
    if not selected:
        return "没有可核对的动作。", "请说明要预演的动作和目标。"
    aircraft = AIRCRAFT.search(text)
    if aircraft:
        lines.insert(0, aircraft[0])
    if branches and not after_arrival:
        lines.insert(1 if aircraft else 0, f"先检查前往{target}的航线")
    analysis = "Qwen 选择动作标签，预演需核对现场状态。"
    if rejected:
        analysis += " 已拦截无原话依据或重复的动作 " + "、".join(ACTIONS[action] for action in dict.fromkeys(rejected)) + "。"
    return analysis, "\n".join(lines)
