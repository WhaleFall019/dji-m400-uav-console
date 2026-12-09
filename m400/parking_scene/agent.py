"""Qwen chooses every search action; there is no scripted search fallback."""
import json
from pathlib import Path
from dataclasses import dataclass, field
from time import perf_counter
from urllib.request import Request, urlopen


THINKING_ENABLED = True
THINKING_BUDGET = 1536
MAX_OUTPUT_TOKENS = 2048


PROMPT = (Path(__file__).resolve().parent/'nx3/system-prompt.txt').read_text().strip()


class ModelDecisionError(ValueError):
    def __init__(self, message, raw, seconds, payload):
        super().__init__(message)
        self.raw, self.seconds, self.payload = raw, seconds, payload


@dataclass(frozen=True)
class DecisionResult:
    decision: dict
    seconds: float
    payload: dict
    raw: str
    usage: dict
    thinking_used: bool = False
    timings: dict = field(default_factory=dict)


class QwenAgent:
    def __init__(self, url='http://127.0.0.1:18714', model='qwen3-1.7b-v9', label='Mac 本地 Qwen', thinking=None):
        self.url, self.model = url.rstrip('/'), model
        self.label = label
        self.thinking = THINKING_ENABLED if thinking is None else thinking

    def health(self):
        try:
            with urlopen(self.url+'/v1/models',timeout=1) as response:
                models = json.load(response).get('data',[])
            return any(self.model == model.get('id') or self.model in model.get('aliases',[])
                       for model in models if isinstance(model,dict))
        except (OSError,ValueError,TypeError,AttributeError):
            return False

    def decide(self, observation):
        target = observation['target']
        matched_vehicle_id = next(
            (vehicle_id for vehicle_id, plate in observation['observed'] if plate == target),
            None,
        )
        unvisited = observation['unvisited']
        if matched_vehicle_id is not None:
            required_action = 'hover'
            vehicle_ids = [matched_vehicle_id]
        elif unvisited:
            required_action = 'move'
            vehicle_ids = unvisited
        else:
            required_action = 'not_found'
            vehicle_ids = [None]
        vehicle_id_schema = ({'type': 'null'} if required_action == 'not_found'
                             else {'type': 'string', 'enum': vehicle_ids})
        planning_view = {
            'required_action': required_action,
            'matched_vehicle_id': matched_vehicle_id,
            'unvisited': unvisited,
            'pose': observation['pose'],
            'map': observation['map'],
            'recent_actions': observation['recent_actions'],
            'feedback': observation['feedback'],
        }
        schema = {'type':'object','properties':{
            'action':{'type':'string','enum':[required_action]},
            'vehicle_id':vehicle_id_schema,
            'reason':{'type':'string','maxLength':120}},
            'required':['action','vehicle_id','reason'],'additionalProperties':False}
        payload = {'model':self.model,'messages':[{'role':'system','content':PROMPT},
                   {'role':'user','content':json.dumps(planning_view,ensure_ascii=False,separators=(',',':'))}],
                   'temperature':0,'max_tokens':MAX_OUTPUT_TOKENS,'stream':False,
                   'chat_template_kwargs':{'enable_thinking':self.thinking},
                   'response_format':{'type':'json_object','schema':schema}}
        request = Request(self.url+'/v1/chat/completions',data=json.dumps(payload).encode(),
                          headers={'Content-Type':'application/json'})
        started = perf_counter()
        with urlopen(request,timeout=150) as response:
            completion = json.load(response)
        message = completion['choices'][0]['message']
        raw = message['content']
        seconds = round(perf_counter()-started,3)
        try:
            result = json.loads(raw)
        except (ValueError,TypeError) as error:
            raise ModelDecisionError('模型未返回有效 JSON，任务已停止。',raw,seconds,payload) from error
        if (not isinstance(result,dict) or set(result) != {'action','vehicle_id','reason'}
                or result['action'] != required_action
                or not isinstance(result['reason'],str) or len(result['reason'])>120
                or result['vehicle_id'] not in vehicle_ids):
            raise ModelDecisionError('Qwen 返回了无效的动作或车辆编号，任务已停止。',raw,seconds,payload)
        return DecisionResult(result, seconds, payload, raw, completion.get('usage',{}),
                              bool(message.get('reasoning_content','').strip()),
                              completion.get('timings',{}))
