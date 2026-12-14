"""Build a model-owned plan and validate structure and requested flight phases."""
import json
import re
import unicodedata

from .basic_prompt import BASIC_PROMPT
from .command_params import MOTION_STATES, PARAMETER_FIELDS, parameter_lines, valid_params
from skills.catalog import SKILLS,call_nodes,valid_call,planner_prompt


ACTION_LABELS = {
    "navigate": "前往",
    "search": "查找",
    "inspect": "巡检",
    "check_route": "检查航线",
    "photo": "拍照",
    "record": "录像",
    "return_home": "返航",
    "hover": "悬停",
    "rotate": "旋转",
    "relative_move": "相对移动",
    "follow": "跟踪",
    "recon": "定向侦察",
    "stop_follow": "停止跟踪",
    "wait": "等待",
    "listen": "试听",
    "takeoff": "起飞",
    "land": "降落",
}
# This hint only opens the separate single-action confirmation flow.
DIRECT_PREFIX = r"(?:(?:请(?:帮我|让)?|帮我|让)?(?:无人机|飞机)?(?:现在|立刻|立即|马上|直接)?)"
DIRECT_SUFFIX = r"(?:吧|一下)?[。.!！]*"
DIRECT_REQUEST = {
    "takeoff": re.compile(DIRECT_PREFIX + r"(?:起飞|升空|离地)" + DIRECT_SUFFIX),
    "land": re.compile(DIRECT_PREFIX + r"(?:降落|落地|落回地面|着陆)" + DIRECT_SUFFIX),
}
MAX_STEPS = 8
MAX_CONDITION_DEPTH = 2
SCOPE_RULES = """每条口令是增量任务，只规划本次正面要求的动作，不补完整飞行流程。没有明确要求起飞、降落、返航时，禁止添加 takeoff、land、return_home；不要为移动补起飞，也不要在任务末尾补降落或悬停。「在空中」「已经起飞」是状态描述，禁止再规划起飞；否定和已完成的动作不加入计划。
画图形只拆解构成形状的移动。正方形必须有四条边，可用前、右、后、左闭合，四边使用原话给出的统一边长；缺少边长就省略 distance_m，等待补充，不能猜距离。原话没有任何数值时，params 只保留方向，禁止生成距离、高度或时长。逐一核对起飞和降落：明确要求的必须保留，没有要求的不得出现。"""
SQUARE_EXAMPLE = """
原话：在空中画一个正方形
计划：{"steps":[{"action":"relative_move","params":{"direction":"forward"}},{"action":"relative_move","params":{"direction":"right"}},{"action":"relative_move","params":{"direction":"backward"}},{"action":"relative_move","params":{"direction":"left"}}]}
原话：飞机已经起飞，在空中画一个正方形
计划：{"steps":[{"action":"relative_move","params":{"direction":"forward"}},{"action":"relative_move","params":{"direction":"right"}},{"action":"relative_move","params":{"direction":"backward"}},{"action":"relative_move","params":{"direction":"left"}}]}
原话：起飞三米，在空中画边长两米的正方形，然后降落
计划：{"steps":[{"action":"takeoff","params":{"target_height_m":3}},{"action":"relative_move","params":{"direction":"forward","distance_m":2}},{"action":"relative_move","params":{"direction":"right","distance_m":2}},{"action":"relative_move","params":{"direction":"backward","distance_m":2}},{"action":"relative_move","params":{"direction":"left","distance_m":2}},{"action":"land"}]}"""
PROMPT = """你是 M400 的任务规划器。读完整指令，只返回 {"steps":[节点]}。保留目标、顺序、条件、重复动作和明确参数。
动作节点包含 action，target 用于地点或对象，可省略。params 是可选的结构化参数，数值必须为 JSON 数字，使用米、秒和度。所有方向和数值取自本次原话。后退或后移是 backward，前进是 forward。左、右、上、下分别是 left、right、up、down。
动作参数如下。takeoff 用 target_height_m（相对起飞点高度）。relative_move 用 direction 和 distance_m。hover、wait、record 用 duration_s。rotate 用 direction（left 或 right）和 angle_deg。photo 用 count。params 只填写原话明确给出的字段，缺少的字段省略，全部未给出时省略 params。保留明确的方向，不补造距离、角度或时长。用 target 保留明确的对象和航点，前往、后退、悬停属于动作，不填写到 target。航点字母和数字按原顺序保留。
每一步独立取参数。后一步未说距离时，不沿用前一步的距离；未说转角时只保留转向。数字只能来自该动作对应的原话，不能使用常见默认值。
条件用 {"if":"判断条件","then":[步骤],"else":[可选步骤]}。循环用 {"repeat":[每轮步骤],"if":"成功条件","then":[成功后的步骤],"else":[下一轮前的步骤],"end":"结束条件","on_exhausted":[到达限制时的步骤]}。循环只需 repeat，其余依照任务填写。只执行一次的前置动作位于循环之前。
动作名为 __ACTIONS__。
原话：升到四米再悬停五秒
计划：{"steps":[{"action":"takeoff","params":{"target_height_m":4}},{"action":"hover","params":{"duration_s":5}}]}
原话：后移四米
计划：{"steps":[{"action":"relative_move","params":{"direction":"backward","distance_m":4}}]}
原话：右移六米
计划：{"steps":[{"action":"relative_move","params":{"direction":"right","distance_m":6}}]}
原话：左转再后退两米然后继续后退
计划：{"steps":[{"action":"rotate","params":{"direction":"left"}},{"action":"relative_move","params":{"direction":"backward","distance_m":2}},{"action":"relative_move","params":{"direction":"backward"}}]}
原话：到 F 七六检查货架标签，如果看清就录像，否则前往下一个货架继续检查
计划：{"steps":[{"action":"navigate","target":"F76"},{"repeat":[{"action":"inspect","target":"货架标签"}],"if":"看清","then":[{"action":"record"}],"else":[{"action":"navigate","target":"下一个货架"}]}]}
原话：若温度偏高就录像并返航，否则等三秒
计划：{"steps":[{"if":"温度偏高","then":[{"action":"record"},{"action":"return_home"}],"else":[{"action":"wait","params":{"duration_s":3}}]}]}
单一指令「起飞」输出 {"steps":[{"action":"takeoff"}]}。没有任务时返回 {"steps":[]}。""".replace(
    "__ACTIONS__", "、".join(f"{name}（{label}）" for name, label in ACTION_LABELS.items() if name not in {'follow','recon','stop_follow'})
)

PROMPT = SCOPE_RULES + "\n" + PROMPT + SQUARE_EXAMPLE
PROMPT += '\n'+planner_prompt()

RETRY_FEEDBACK = "\n上一份输出有误。请按反馈重新生成完整且符合 steps JSON 格式的计划。\n"
PHASE_REQUESTS = {
    "takeoff": re.compile(r"起飞(?!点|位置|高度|参数|条件)|升空|离地|升起|(?:上升|升|飞)(?:到|至)(?=[零〇一二两三四五六七八九十百点\d.]+米)"),
    "land": re.compile(r"降落(?!点|位置|高度|参数|条件)|落地(?!点|位置)|落回地面|着陆(?!点|位置)"),
    "return_home": re.compile(r"返航|返回起飞点"),
}
IDLE_REQUESTS = {
    'hover': re.compile(r'悬停|停住|停在(?:原地|空中)|原地停留|保持(?:当前位置|位置|高度)|停(?:留)?(?=[零〇一二两三四五六七八九十百点\d.]+秒)'),
    'wait': re.compile(r'等待|等(?=[零〇一二两三四五六七八九十百点\d.]+秒)|停留'),
}
SCOPED_REQUESTS = {**PHASE_REQUESTS, **IDLE_REQUESTS}
NON_REQUEST_PREFIX = re.compile(
    r"(?:不要|不用|不必|不需要|无需|禁止|切勿|不能|不可|别|不|已经|已)"
    r"(?:(?:再|先|自动|自行|擅自|执行|进行|完成|让|无人机|飞机|从|地面|了|和|或|及|以及|并且|并|、)|起飞|升空|离地|升起|降落|落地|着陆|悬停|等待|停留)*$"
)


def requested_flight_phase(action, text):
    spoken = re.sub(r"\s+", "", unicodedata.normalize("NFKC", text))
    return any(not NON_REQUEST_PREFIX.search(spoken[:match.start()])
               and not (action in IDLE_REQUESTS and re.search(r'(?:停止|取消|结束|退出|关闭)(?:当前的?)?$',spoken[:match.start()]))
               for match in SCOPED_REQUESTS[action].finditer(spoken))


def flight_phases(steps):
    for step in steps:
        if step.get("action") in PHASE_REQUESTS:
            yield step["action"]
        for branch in ("repeat", "then", "else", "on_exhausted"):
            if branch in step:
                yield from flight_phases(step[branch])


def text_field(limit):
    return {"type": "string", "minLength": 1, "maxLength": limit}


def has_explicit_number(text):
    spoken = unicodedata.normalize('NFKC', text).lower()
    return bool(re.search(r'\d|[零〇一二两三四五六七八九十百千万]+(?:点[零〇一二两三四五六七八九]+)?(?:米|m|秒|s|度|分钟|分|张|次)', spoken))


def stop_only_request(text):
    spoken = re.sub(r'\s+', '', unicodedata.normalize('NFKC', text))
    return bool(re.fullmatch(r'(?:请|请帮我|帮我|现在|立即|马上)?(?:停止|关闭|结束|取消)(?:当前的?|正在进行的?)?(?:人员|目标)?(?:识别|检测|跟踪|侦察|侦查|视觉)(?:任务|功能)?[。！!.]*', spoken))


def stop_calls():
    nodes = call_nodes()
    detect = nodes[0]
    detect['properties']['args'] = {'type':'object', 'properties':{'enabled':{'const':False}},
                                  'required':['enabled'], 'additionalProperties':False}
    return {'type':'array','items':{'anyOf':[detect,nodes[-1]]},'minItems':1,'maxItems':1}


def step_list(depth, numeric_params=True, requested=None):
    allowed = lambda name: requested is None or name not in SCOPED_REQUESTS or name in requested
    def action_node(names, fields=None):
        properties = {"action": {"type": "string", "enum": names}}
        if not set(names) <= {'takeoff','land','return_home','relative_move','hover','wait','rotate'}:
            properties['target'] = text_field(120)
        if fields:
            properties["params"] = {
                "type": "object", "properties": fields, "minProperties": 1, "additionalProperties": False,
            }
        return {"type": "object", "properties": properties, "required": ["action"], "additionalProperties": False}

    items = [action_node([name]) for name in ACTION_LABELS if name not in PARAMETER_FIELDS and name not in {'follow','recon','stop_follow'} and allowed(name)]+call_nodes()
    items.extend(action_node([name], fields if numeric_params else {k:v for k,v in fields.items() if v['type']=='string' or k=='heading_deg'})
                 for name, fields in PARAMETER_FIELDS.items() if name not in {'follow','recon'} and allowed(name))
    if depth:
        children = step_list(depth - 1, numeric_params, requested)
        required_children = {**children, "minItems": 1}
        branches = {"if": text_field(180), "then": required_children, "else": children}
        items.extend((
            {"type": "object", "properties": branches,
             "required": ["if", "then"], "additionalProperties": False},
            {"type": "object", "properties": {"repeat": required_children, **branches,
                                                "end": text_field(180), "on_exhausted": children},
             "required": ["repeat"], "additionalProperties": False},
        ))
    return {"type": "array", "items": {"anyOf": items}, "maxItems": MAX_STEPS}


def request_plan(text, feedback="", *, attempt=0, basic=False):
    base = BASIC_PROMPT if basic else PROMPT
    prompt = base + RETRY_FEEDBACK + feedback if feedback else base
    return {
        "messages": [{"role": "system", "content": prompt}, {"role": "user", "content": text}],
        "temperature": 0.22 if attempt >= 2 else 0,
        "seed": 1147 + attempt,
        "max_tokens": 460,
        "response_format": {
            "type": "json_object",
            "schema": {
                "type": "object",
                "properties": {"steps": stop_calls() if stop_only_request(text) else step_list(0 if basic else MAX_CONDITION_DEPTH, has_explicit_number(text),
                    {action for action in SCOPED_REQUESTS if requested_flight_phase(action,text)})},
                "required": ["steps"],
                "additionalProperties": False,
            },
        },
    }


def text_value(value, limit):
    return isinstance(value, str) and bool(value.strip()) and len(value) <= limit


def valid_steps(steps, depth=MAX_CONDITION_DEPTH):
    if not isinstance(steps, list) or len(steps) > MAX_STEPS:
        return False
    for step in steps:
        if not isinstance(step, dict):
            return False
        if 'skill' in step:
            if not valid_call(step):return False
            continue
        if "if" in step or "repeat" in step:
            loop = "repeat" in step
            required = {"repeat"} if loop else {"if", "then"}
            optional = {"if", "then", "else", "end", "on_exhausted"} if loop else {"else"}
            branches = ("repeat", "then", "else", "on_exhausted") if loop else ("then", "else")
            if (depth <= 0 or not required <= step.keys() <= required | optional
                    or ("if" in step and not text_value(step["if"], 180))
                    or (loop and ("then" in step or "else" in step) and "if" not in step)
                    or (loop and "on_exhausted" in step and "end" not in step)
                    or ("end" in step and not text_value(step["end"], 180))
                    or any(not step[key] for key in branches if key in required)
                    or not all(valid_steps(step[key], depth - 1) for key in branches if key in step)):
                return False
        else:
            action = step.get("action")
            if (not isinstance(action, str) or action not in ACTION_LABELS
                    or not step.keys() <= {"action", "target", "params"}
                    or ("target" in step and not text_value(step["target"], 120))
                    or ("params" in step and not valid_params(action, step["params"], partial=True))):
                return False
    return True


def unique_object(fields):
    result = dict(fields)
    if len(fields) != len(result):
        raise ValueError("duplicate field")
    return result


def describe_steps(steps, issues, indent=""):
    lines = []
    for index, step in enumerate(steps, 1):
        prefix = f"{indent}{index}. "
        if 'skill' in step:
            lines.append(prefix+SKILLS[step['skill']]['title'])
            lines.extend(f"{indent}   {key}: {value}" for key,value in step['args'].items())
            continue
        if "repeat" in step:
            issues.add("循环及现场条件仅供文本预演。")
            child_indent = indent + "   "
            lines.append(f"{prefix}重复执行：")
            lines.extend(describe_steps(step["repeat"], issues, child_indent))
            if "if" in step:
                lines.append(f"{child_indent}如果{step['if']}：")
                lines.extend(describe_steps(step.get("then", []), issues, child_indent + "   "))
                lines.append(f"{child_indent}随后结束循环。")
            if step.get("else"):
                lines.append(f"{child_indent}条件未满足且可继续时：")
                lines.extend(describe_steps(step["else"], issues, child_indent + "   "))
                lines.append(f"{child_indent}然后开始下一轮。")
            end = step.get("end")
            if step.get("on_exhausted"):
                lines.append(f"{child_indent}达到结束条件「{end}」时：")
                lines.extend(describe_steps(step["on_exhausted"], issues, child_indent + "   "))
            elif end:
                lines.append(f"{child_indent}结束条件：{end}")
            continue
        if "if" in step:
            issues.add("现场条件尚未接入自动判断。")
            lines.append(f"{prefix}如果{step['if']}：")
            lines.extend(describe_steps(step["then"], issues, indent + "   "))
            if step.get("else"):
                lines.append(f"{indent}   否则：")
                lines.extend(describe_steps(step["else"], issues, indent + "      "))
            continue
        action = step["action"]
        label = ACTION_LABELS[action]
        target = step.get("target", "")
        params = step.get("params", {})
        lines.append(f"{prefix}{label}{(' ' + target) if target else ''}")
        lines.extend(f"{indent}   {field}" for field in parameter_lines(params))
        if action in {"navigate", "check_route"}:
            issues.add("航点和航线尚未通过实机地图验证。")
        if action not in DIRECT_REQUEST and action not in MOTION_STATES and action not in {'follow','recon','stop_follow','return_home'}:
            issues.add(f"「{label}」未接入此控制台的自动执行。")
    return lines


def direct_action_hint(steps, text):
    if len(steps) != 1 or steps[0].keys() != {"action"}:
        return None
    action = steps[0]["action"]
    verb = DIRECT_REQUEST.get(action)
    spoken = re.sub(r"\s+", "", unicodedata.normalize("NFKC", text))
    return action if verb and verb.fullmatch(spoken) else None


def filter_model_steps(steps, requested, discarded, depth=MAX_CONDITION_DEPTH, path="steps", numeric_params=True, only_stop=False):
    accepted = []
    for index, original in enumerate(steps):
        location = f"{path}[{index}]"
        step = dict(original) if isinstance(original, dict) else original
        if isinstance(step, dict) and depth > 0:
            for branch in ("repeat", "then", "else", "on_exhausted"):
                if isinstance(step.get(branch), list):
                    step[branch] = filter_model_steps(step[branch], requested, discarded, depth - 1,
                                                     location + "." + branch, numeric_params, only_stop)
        reason = None
        if not valid_steps([step], depth):
            reason = "动作、技能或参数格式无效"
        elif step.get("action") in SCOPED_REQUESTS and step["action"] not in requested:
            reason = "原话未要求此动作"
        elif only_stop and not (step.get('skill')=='visual_stop'
                                or step.get('skill')=='person_detect' and step['args'].get('enabled') is False
                                or step.get('action')=='stop_follow'):
            reason = "停止视觉任务口令不得执行其他动作"
        elif not numeric_params and any(k!='heading_deg' and type(value) in (int,float) for k,value in step.get('params',{}).items()):
            reason = "原话没有明确数值，丢弃模型补造参数的动作"
        if reason:
            discarded.append({"path": location, "step": original, "reason": reason})
        else:
            accepted.append(step)
    return accepted


def render_plan(raw, text):
    try:
        plan = json.loads(raw, object_pairs_hook=unique_object)
    except (TypeError, ValueError):
        plan = None
    if (not isinstance(plan, dict) or plan.keys() != {"steps"}
            or not isinstance(plan["steps"], list) or len(plan["steps"]) > MAX_STEPS):
        return {
            "plan": None, "mode": "preview", "command": "模型返回的结构化计划无效。",
            "analysis": "计划必须包含 steps 数组及符合 Schema 的节点。", "direct_action": None, "retry": True,
        }
    requested = {action for action in SCOPED_REQUESTS if requested_flight_phase(action, text)}
    requested_phases = requested & PHASE_REQUESTS.keys()
    discarded = []
    steps = filter_model_steps(plan["steps"], requested, discarded,
                              numeric_params=has_explicit_number(text), only_stop=stop_only_request(text))
    plan = {"steps": steps}
    dropped = {"discarded_steps": discarded} if discarded else {}
    note = f"已丢弃 {len(discarded)} 个无效动作，未加入执行队列。" if discarded else ""
    actual_phases = set(flight_phases(steps))
    missing = sorted(requested_phases - actual_phases)
    if missing and not discarded:
        names = "、".join(ACTION_LABELS[action] for action in missing)
        return {
            "plan": None, "mode": "preview", "command": "模型遗漏了原话明确要求的起降动作。",
            "analysis": f"原话正面要求「{names}」。重新生成完整计划，按原话顺序保留这些动作。",
            "direct_action": None, "retry": True,
        }
    if not steps:
        return {
            "plan": plan, "mode": "preview", "command": "没有识别到任务动作。",
            "analysis": note, "direct_action": None, **dropped,
        }
    issues = set()
    lines = describe_steps(steps, issues)
    return {
        "plan": plan,
        "mode": "conditional_preview" if any("if" in step or "repeat" in step for step in steps) else "preview",
        "command": "\n".join(lines),
        "analysis": " ".join(filter(None, (note, *sorted(issues)))),
        "direct_action": direct_action_hint(steps, text),
        **dropped,
    }
