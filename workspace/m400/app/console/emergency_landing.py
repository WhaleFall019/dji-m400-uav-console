"""Give the operator's stop-and-land command priority and track touchdown."""
from threading import Lock, Thread
from time import monotonic, sleep
from ros_bridge.psdk_client import BridgeError


class EmergencyLanding:
    def __init__(self, controller):
        self.controller = controller
        self.lock = Lock()
        self.state = {'active':False, 'phase':'idle'}

    def snapshot(self):
        with self.lock:
            return dict(self.state)

    def start(self, stop_tasks=None):
        with self.lock:
            if self.state['active']:
                return {'queued':True}
            self.state = {'active':True, 'phase':'stopping'}
        try:
            if stop_tasks is not None:
                stop_tasks()
            result = self.controller._request(b'PRIORITY_LAND\n')
            if result.get('queued') is not True:
                with self.lock:
                    self.state = {'active':False, 'phase':'unconfirmed',
                                  'reason':result.get('reason', '降落请求未被接受。')}
                return result
            with self.lock:
                self.state = {'active':True, 'phase':'descending'}
            Thread(target=self.monitor, daemon=True).start()
            return result
        except BaseException:
            with self.lock:
                self.state = {'active':False, 'phase':'unconfirmed', 'reason':'降落请求未取得回执。'}
            raise

    def monitor(self):
        deadline, confirmed = monotonic() + 120, 0
        reason = '等待飞控确认降落超时。'
        while monotonic() < deadline:
            try:
                state = self.controller.vehicle_state()
                if state.get('flight_state') == 'ground':
                    with self.lock:
                        self.state = {'active':False, 'phase':'landed'}
                    return
                height = state.get('height_fusion_m')
                if (state.get('flight_state') == 'air' and type(height) in (int, float)
                        and 0 <= height <= 0.7 and monotonic() - confirmed >= 3):
                    self.controller.queue('confirm_landing')
                    confirmed = monotonic()
            except BridgeError as error:
                reason = str(error)
            sleep(.3)
        with self.lock:
            self.state = {'active':False, 'phase':'unconfirmed', 'reason':reason}
