"""Discard invalid actions before creating an executable plan or queue entry."""
from copy import deepcopy

from ros_bridge.simulator_client import SimulationError, validate_plan
from ros_bridge.psdk_client import BridgeError


class NoExecutableActions(SimulationError):
    def __init__(self, discarded):
        super().__init__('动作已丢弃：' + (discarded[0]['reason'] if discarded else '没有有效动作。'))
        self.discarded_steps = discarded


def filter_basic_plan(plan, flight_state=None):
    steps = plan.get('steps') if isinstance(plan, dict) else None
    if not isinstance(steps, list) or len(steps) > 8 or plan.keys() != {'steps'}:
        raise SimulationError('基础执行接受最多 8 个顺序动作。')
    accepted, discarded = [], []
    expected = flight_state if flight_state in ('air', 'ground') else None
    for index, step in enumerate(steps):
        try:
            validate_plan({'steps': [step]})
            action = step['action']
            if expected is not None:
                if action == 'takeoff' and expected != 'ground':
                    raise SimulationError('飞机已在空中，丢弃重复起飞。')
                if action not in ('takeoff', 'wait') and expected != 'air':
                    raise SimulationError('飞机在地面，此动作需要在空中执行。')
                if action == 'takeoff':
                    expected = 'air'
                elif action in ('land', 'return_home'):
                    expected = 'ground'
        except SimulationError as error:
            discarded.append({'path': f'steps[{index}]', 'step': deepcopy(step), 'reason': str(error)})
        else:
            accepted.append(deepcopy(step))
    return {'steps': accepted}, discarded


def admit_preview(result, key, prepare):
    """The UI receives only admitted actions; raw model JSON remains separate."""
    try:
        prepared = prepare(result['plan'])
    except (SimulationError, BridgeError) as error:
        rejected = getattr(error, 'discarded_steps', None)
        if rejected is None:
            rejected = [{'path': f'steps[{i}]', 'step': step, 'reason': str(error)}
                        for i, step in enumerate(result['plan']['steps'])]
        result['discarded_steps'] = result.get('discarded_steps', []) + rejected
        result['plan'] = {'steps': []}
        result['command'] = '没有可执行动作。'
        result['direct_action'] = None
        result['analysis'] = ' '.join(filter(None, (result.get('analysis'), str(error),
                                                   '未加入执行队列，请重新下达有效指令。')))
    else:
        result[key] = prepared
        result['plan'] = deepcopy(prepared['plan'])
        discarded = prepared.get('discarded_steps', [])
        if discarded:
            result['discarded_steps'] = result.get('discarded_steps', []) + discarded
            result['analysis'] = ' '.join(filter(None, (result.get('analysis'),
                f'已丢弃 {len(discarded)} 个不可执行动作，其余动作按原顺序执行。')))
    return result
