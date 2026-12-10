"""Gate the M400 simulator ROS endpoints on fresh Assistant 2 simulator frames."""
import json
from threading import Lock
from urllib.request import urlopen

from .psdk_client import BridgeError, LocalController

SIMULATOR_REASONS={
    'assistant_not_connected':'Mac 状态桥接已连通，正在等待 Assistant 2 启动。',
    'm400_not_connected':'已连接 Assistant 2，尚未检测到通过 USB 连接的 M400。',
    'simulator_channel_connecting':'已连接 Assistant 2 和 M400，正在连接仿真状态通道。',
    'simulator_not_running':'已连接 Assistant 2 和 M400，请在 Assistant 2 中启动仿真。',
    'simulator_frame_expired':'已连接 Assistant 2，仿真已暂停或状态帧停止更新。',
}


def simulator_state(session_id=None):
    try:
        with urlopen('http://127.0.0.1:18106/state', timeout=0.5) as response:
            state = json.load(response)
    except (OSError, ValueError) as error:
        raise BridgeError('Mac 仿真桥接未连通，正在等待 SSH 自动重连或重新认证。') from error
    if isinstance(state,dict) and state.get('ready') is not True and state.get('reason') in SIMULATOR_REASONS:
        raise BridgeError(SIMULATOR_REASONS[state['reason']])
    if (not isinstance(state, dict) or state.get('ready') is not True
            or state.get('aircraft') != 'pm440' or not isinstance(state.get('session_id'), str)
            or type(state.get('age_ms')) not in (int, float) or not 0 <= state['age_ms'] < 500
            or not isinstance(state.get('state'), dict)):
        raise BridgeError('Assistant 2 的 M400 仿真未运行或状态已过期。')
    if session_id is not None and state['session_id'] != session_id:
        raise BridgeError('仿真会话已改变，请重新生成指令。')
    return state


class SimulatorController(LocalController):
    def __init__(self, path):
        super().__init__(path)
        self.sessions = {}
        self.lock = Lock()

    def queue(self, action):
        if action not in ('takeoff', 'land', 'return_home'):
            raise BridgeError('仿真接口不支持这项动作。')
        simulator_state()
        if action == 'takeoff':
            return self._request(b'SIMULATION_TAKEOFF\n')
        return super().queue(action)

    def vehicle_state(self):
        state = super().vehicle_state()
        try:
            simulator_state()
        except BridgeError:
            state.update(motion_available=False, motion_reason='simulator_unavailable')
        return state

    def start_motion(self, goal_id, kind, values):
        state = simulator_state()
        reply = super().start_motion(goal_id, kind, values)
        if reply.get('accepted') is True:
            with self.lock:
                self.sessions[goal_id] = state['session_id']
        return reply

    def motion_status(self, goal_id):
        with self.lock:
            session = self.sessions.get(goal_id)
        if session is None:
            raise BridgeError('仿真动作不存在。')
        simulator_state(session)
        reply = super().motion_status(goal_id)
        if reply.get('phase') not in ('queued', 'running'):
            with self.lock:
                self.sessions.pop(goal_id, None)
        return reply

    def cancel_motion(self, goal_id):
        with self.lock:
            self.sessions.pop(goal_id, None)
        return super().cancel_motion(goal_id)
