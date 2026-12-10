"""Conservative matching of ASR near-homophones for the five flight verbs."""

import re


# Each pair describes the allowed near-homophones for the two syllables.
SOUNDS = {
    "起飞": ("起启其齐旗企气", "飞非菲费"),
    "降落": ("降将江", "落洛络"),
    "拍照": ("拍牌排", "照罩召"),
    "返航": ("返反饭", "航杭"),
    "前往": ("前钱牵千潜", "往网望"),
}
SPOKEN_ACTIONS = "|".join(f"[{first}][ \t]*[{second}]" for first, second in SOUNDS.values())
ACTION_WORD = re.compile("|".join(
    f"(?P<{action}>[{first}][ \t]*[{second}])"
    for action, (first, second) in SOUNDS.items()
))
ACTION_POSITION = re.compile(
    r"(?:[0-9一二两三四五六七八九十]+号(?:无人)?机|无人机|"
    r"请|请让|让|帮我|先|再|然后|之后|后|并|就|直接|立即|马上|现在|准备|"
    r"不要|不用|不必|禁止|别|无需|能否|能不能|是否|(?:可以|可行|能到|到不了)(?:的话)?|"
    r"到达|到点|已到|飞机前部|飞机头部|飞机尾部|机鼻|机头|机尾|"
    rf"[A-Z]点|目标点|拍摄点|沙发|椅子|{SPOKEN_ACTIONS})$",
    re.IGNORECASE,
)
PHOTO_NOUN_LEFT = re.compile(r"(?:车|车辆|机动车|汽车|公交车|货车|行驶|驾驶|的|拍|拍摄|查看|检查|查询|识别|读取)$")
PHOTO_NOUN_RIGHT = re.compile(r"^(?:的|号|号码|识别|信息|登记|申请|办理|照片)")
CLAUSE_PUNCTUATION = " \t\r\n，,、。.!！?？：:；;"


def correct_transcript(text):
    """Correct likely action slots while preserving all surrounding wording."""
    corrections = []

    def replace(match):
        action = match.lastgroup
        original = match.group()
        if original == action:
            return original

        left = re.sub(r"[ \t]+", "", text[:match.start()]).rstrip(CLAUSE_PUNCTUATION)
        right = text[match.end():].lstrip(CLAUSE_PUNCTUATION)
        if left and not ACTION_POSITION.search(left):
            return original
        if action == "拍照" and (PHOTO_NOUN_LEFT.search(left) or PHOTO_NOUN_RIGHT.match(right)):
            return original
        if action == "降落" and "".join(original.split()) == "将落" and right.startswith(("下", "幕", "泪")):
            return original

        correction = {"from": original, "to": action}
        if correction not in corrections:
            corrections.append(correction)
        return action

    return ACTION_WORD.sub(replace, text), corrections
