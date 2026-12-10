"""Typed parameters shared by the plan protocol and M400 command transport."""
from math import isfinite


DIRECTION_LABELS = {"forward": "前", "backward": "后", "left": "左", "right": "右", "up": "上", "down": "下"}
DIRECTION_VECTORS = {
    "forward": (1, 0, 0), "backward": (-1, 0, 0), "left": (0, 1, 0),
    "right": (0, -1, 0), "up": (0, 0, 1), "down": (0, 0, -1),
}
DURATION = {"duration_s": {"type": "number"}}
PARAMETER_FIELDS = {
    "takeoff": {"target_height_m": {"type": "number"}},
    "relative_move": {"direction": {"type": "string", "enum": list(DIRECTION_LABELS)}, "distance_m": {"type": "number"}},
    "hover": DURATION,
    "wait": DURATION,
    "rotate": {"direction": {"type": "string", "enum": ["left", "right"]}, "angle_deg": {"type": "number"}},
    "photo": {"count": {"type": "integer"}},
    "record": DURATION,
    "follow": {"target_id":{"type":"integer"},"speed_mps":{"type":"number"},"height_fraction":{"type":"number"}},
    "recon": {"heading_deg":{"type":"number"},"speed_mps":{"type":"number"},"height_fraction":{"type":"number"}},
}
MOTION_STATES = {"takeoff": "ground", "relative_move": "air", "hover": "air", "rotate": "air"}
PARAMETER_LABELS = {
    "target_height_m": ("目标高度", "米"), "direction": ("方向", ""), "distance_m": ("距离", "米"),
    "duration_s": ("时长", "秒"), "angle_deg": ("角度", "度"), "count": ("数量", "张"),
    "target_id":("人员编号",""),"heading_deg":("侦察方位","度"),
    "speed_mps":("跟踪速度上限","米/秒"),"height_fraction":("目标画面高度比例",""),
}


def valid_params(action, params, partial=False):
    fields = PARAMETER_FIELDS.get(action)
    if fields is None or not isinstance(params, dict) or not params or not params.keys() <= fields.keys():
        return False
    if not partial and params.keys() != fields.keys():
        return False
    for name, value in params.items():
        field = fields[name]
        if "enum" in field:
            if not isinstance(value, str) or value not in field["enum"]:
                return False
        elif name == 'heading_deg':
            if type(value) not in (int,float) or not 0 <= value < 360 or not isfinite(value):
                return False
        elif field["type"] == "integer":
            if type(value) is not int or value <= 0:
                return False
        elif type(value) not in (int, float) or not 0 < value <= 1.7976931348623157e308 or not isfinite(value):
            # Bound the value to the float64 range used by ROS before conversion.
            return False
    return True


def parameter_lines(params):
    lines = []
    for name, value in params.items():
        label, unit = PARAMETER_LABELS[name]
        if name == "direction":
            value = DIRECTION_LABELS[value]
        lines.append(f"{label} {value}{' ' + unit if unit else ''}")
    return lines
