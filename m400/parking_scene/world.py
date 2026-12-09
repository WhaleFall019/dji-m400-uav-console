"""Local parking scene, ideal pass-over observations, and independent verdicts."""
from copy import deepcopy
from math import hypot, isfinite
from random import Random
from threading import RLock
import re


LAYOUT = [(20, -12, 'top'), (13, -12, 'top'), (6, -12, 'top'),
          (0, -7.5, 'left'), (0, -2.5, 'left'), (0, 2.5, 'left'), (0, 7.5, 'left'),
          (6, 12, 'bottom'), (13, 12, 'bottom'), (20, 12, 'bottom')]
LOTS = [{'id':'A', 'x':-32, 'z':0}, {'id':'B', 'x':10, 'z':0}]


def normalize_plate(value):
    if not isinstance(value, str):
        raise ValueError('请输入目标车牌。')
    plate = re.sub(r'\s+', '', value).upper()
    if not re.fullmatch(r'苏[A-Z][0-9]{6}', plate):
        raise ValueError('请使用仿真车牌格式，例如苏B000007，保留六位数字。')
    return plate


class ParkingWorld:
    def __init__(self, seed=None):
        self.lock = RLock()
        self.generation = 0
        self.speed = 6.0
        self.radius = 2.0
        self.height = 3.0
        self.reset(seed)

    def reset(self, seed=None):
        with self.lock:
            self.generation += 1
            self.seed = seed
            self.cars = []
            random = Random(seed)
            for lot in LOTS:
                numbers = list(range(1, 11))
                if seed is not None:
                    if lot['id'] == 'A':
                        tail = numbers[1:]; random.shuffle(tail); numbers = [1] + tail
                    else:
                        random.shuffle(numbers)
                for index, ((x, z, side), number) in enumerate(zip(LAYOUT, numbers), 1):
                    car_id = f"{lot['id']}{index:02d}"
                    self.cars.append({'id':car_id, 'lot':lot['id'], 'side':side,
                                      'x':lot['x']+x, 'z':z,
                                      'plate':f"苏{lot['id']}{number:06d}"})
            start = self.car('A01')
            self.pose = {'x':start['x'], 'y':self.height, 'z':start['z'], 'yaw':0., 'speed':0.}
            self.goal = '苏B000007'
            self.phase = 'idle'
            self.clock = self.started_at = 0.
            self.distance = 0.
            self.started_distance = 0.
            self.finished_at = None
            self.motion = None
            self.hold = None
            self.hold_seconds = 0.
            self.observed = {}
            self.events = []
            self.trail = []
            self.decisions = []
            self.mode = 'manual'
            self.feedback = '位于 A01 上方，已自动获得起点车辆车牌。'
            self.verdict = None
            self.observe_segment(self.pose, self.pose)
            return self.snapshot()

    def car(self, car_id):
        found = next((c for c in self.cars if c['id'] == car_id), None)
        if found is None:
            raise ValueError('车辆编号无效。')
        return found

    def event(self, kind, **data):
        self.events.append({'sequence':len(self.events)+1, 'seconds':round(self.clock, 2),
                            'kind':kind, **data})

    def start(self, plate, mode='manual'):
        with self.lock:
            if mode not in ('manual', 'qwen'):
                raise ValueError('任务模式无效。')
            self.generation += 1
            self.goal, self.mode = normalize_plate(plate), mode
            self.phase = 'running'
            self.started_at = self.clock
            self.started_distance = self.distance
            self.finished_at = None
            self.motion = self.hold = None
            self.hold_seconds = 0.
            self.verdict = None
            self.decisions = []
            self.feedback = '目标已设置，等待下一项移动决策。'
            self.event('task', target=self.goal, mode=mode)
            return self.generation

    def observe_segment(self, before, after):
        if not 1.6 <= after['y'] <= 8:
            return
        dx, dz = after['x']-before['x'], after['z']-before['z']
        length2 = dx*dx + dz*dz
        for car in self.cars:
            if car['id'] in self.observed:
                continue
            t = 0. if not length2 else max(0., min(1., ((car['x']-before['x'])*dx+(car['z']-before['z'])*dz)/length2))
            if hypot(before['x']+t*dx-car['x'], before['z']+t*dz-car['z']) <= self.radius:
                observation = {k:car[k] for k in ('id','lot','plate','x','z')}
                observation['seconds'] = round(self.clock, 2)
                self.observed[car['id']] = observation
                self.event('plate', **observation)

    def hover_point(self, car_id):
        car = self.car(car_id)
        dx, dz = {'top':(0, 4.5), 'left':(4.5, 0), 'bottom':(0, -4.5)}[car['side']]
        return {'x':car['x']+dx, 'y':self.height, 'z':car['z']+dz}

    def command(self, action, car_id=None, generation=None):
        with self.lock:
            if generation is not None and generation != self.generation:
                raise ValueError('旧任务决策已失效。')
            if self.phase not in ('idle', 'running'):
                raise ValueError('请先设置新目标或复位场景。')
            if action == 'not_found':
                if len(self.observed) < 20:
                    raise ValueError('还有未经过的车辆，尚不能确认目标不存在。')
                if any(o['plate'] == self.goal for o in self.observed.values()):
                    raise ValueError('历史观察中已有目标车牌。')
                self.phase = 'not_found'
                self.finished_at = self.clock
                self.motion = self.hold = None
                self.verdict = {'success':False, 'correct_absence':True, 'reason':'已遍历全部车辆，目标不存在。'}
                self.event('verdict', **self.verdict)
                return
            if action not in ('move', 'hover'):
                raise ValueError('只支持移动、车旁悬停或报告未找到；车牌由经过自动触发。')
            car = self.car(car_id)
            if action == 'hover' and car_id not in self.observed:
                raise ValueError('这辆车尚未经过，不能确认其车牌。')
            point = self.hover_point(car_id) if action == 'hover' else {'x':car['x'],'y':self.height,'z':car['z']}
            if (generation is not None and action == 'move'
                    and hypot(self.pose['x']-point['x'],self.pose['z']-point['z']) < .1):
                raise ValueError(f'当前位置已经在 {car_id} 上方，已记录该车牌。请重新决策。')
            self.motion = {'action':action, 'vehicle_id':car_id, 'point':point}
            self.hold = None
            self.hold_seconds = 0.
            self.feedback = f"正在{'飞至车辆上方' if action == 'move' else '前往车旁安全悬停点'}：{car_id}"
            self.event('action', action=action, vehicle_id=car_id)

    def stop(self):
        with self.lock:
            self.generation += 1
            self.motion = self.hold = None
            self.pose['speed'] = 0.
            self.phase = 'stopped'
            self.finished_at = self.clock
            self.feedback = '本地场景移动已停止。'
            self.event('stop')

    def tick(self, dt):
        with self.lock:
            if not isfinite(dt) or not 0 < dt <= 10:
                raise ValueError('场景时间步长无效。')
            self.clock += dt
            before = dict(self.pose)
            self.pose['speed'] = 0.
            if self.motion:
                point = self.motion['point']
                dx, dz = point['x']-self.pose['x'], point['z']-self.pose['z']
                distance = hypot(dx, dz)
                travel = min(self.speed*dt, distance)
                if distance > 0:
                    from math import atan2
                    self.pose['x'] += dx*travel/distance
                    self.pose['z'] += dz*travel/distance
                    self.pose['yaw'] = atan2(dx, dz)
                    self.pose['speed'] = travel/dt
                    self.distance += travel
                if distance <= travel + 1e-8:
                    done = self.motion
                    self.motion = None
                    self.feedback = f"已到达 {done['vehicle_id']}，沿途车牌已自动记录。"
                    self.event('arrived', action=done['action'], vehicle_id=done['vehicle_id'])
                    if done['action'] == 'hover':
                        self.hold = done['vehicle_id']
                        self.feedback = '正在确认连续 3 秒稳定悬停。'
            self.observe_segment(before, self.pose)
            if not self.motion and self.hold:
                expected = self.hover_point(self.hold)
                stable = (hypot(self.pose['x']-expected['x'], self.pose['z']-expected['z']) <= .5
                          and abs(self.pose['y']-expected['y']) <= .5 and self.pose['speed'] <= .2)
                self.hold_seconds = self.hold_seconds + dt if stable else 0.
                if self.hold_seconds >= 3:
                    car = self.car(self.hold)
                    correct = car['plate'] == self.goal
                    self.verdict = {'success':correct, 'vehicle_id':car['id'],
                                    'plate':car['plate'], 'stable_seconds':round(self.hold_seconds,2),
                                    'reason':'已在目标车旁稳定悬停。' if correct else '悬停车辆与目标车牌不符。'}
                    self.event('verdict', **self.verdict)
                    self.feedback = self.verdict['reason']
                    if correct:
                        self.phase = 'succeeded'
                        self.finished_at = self.clock
                    self.hold = None
            if hypot(self.pose['x']-before['x'], self.pose['z']-before['z']) > .05:
                self.trail.append([round(self.pose['x'],2),round(self.pose['y'],2),round(self.pose['z'],2)])
                self.trail = self.trail[-1600:]

    def model_view(self):
        """Provide geometry and actual observations to the planning adapter."""
        with self.lock:
            return {'target':self.goal, 'pose':{k:round(v,2) for k,v in self.pose.items()},
                    'map':[[c['id'],c['x'],c['z']] for c in self.cars],
                    'observed':[[o['id'],o['plate']] for o in self.observed.values()],
                    'unvisited':[c['id'] for c in self.cars if c['id'] not in self.observed],
                    'recent_actions':[{'action':d['decision']['action'],'vehicle_id':d['decision']['vehicle_id'],
                                       'error':d.get('error')} for d in self.decisions[-3:] if d.get('decision')],
                    'feedback':self.feedback}

    def snapshot(self):
        with self.lock:
            return deepcopy({'generation':self.generation, 'backend':'local_scene', 'seed':self.seed,
                             'lots':LOTS, 'cars':self.cars, 'pose':self.pose, 'target':self.goal,
                             'phase':self.phase, 'mode':self.mode, 'motion':self.motion, 'hold':self.hold,
                             'hold_seconds':round(self.hold_seconds,1), 'observed':list(self.observed.values()),
                             'events':self.events[-100:], 'trail':self.trail, 'verdict':self.verdict,
                             'feedback':self.feedback, 'decisions':self.decisions[-60:],
                             'metrics':{'distance_m':round(self.distance,1), 'seen':len(self.observed),
                                        'task_distance_m':round(self.distance-self.started_distance,1),
                                        'elapsed_s':round((self.clock if self.finished_at is None else self.finished_at)-self.started_at,1)}})
