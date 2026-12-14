"""Keep Python/ROS warm between confirmed tasks; never execute on startup."""
import json
import signal
import sys
from diagnostics.trace import scope,event
from .client_context import acquire
from .simulator_client import SimulationRunner
from .flight_client import FlightRunner
from .motion_client import action_type

runner=None
stopping=False

def stop(*_):
    global stopping
    stopping=True
    if runner is None:raise SystemExit(0)
    runner.cancelled=True

def main():
    global runner
    mode=sys.argv[1]
    if mode not in ('flight','simulation'):return 2
    acquire(mode)
    signal.signal(signal.SIGTERM,stop)
    # Import generated action interfaces before the first command arrives.
    for action in ('relative_move','rotate','hover'):action_type(action)
    from std_srvs.srv import Trigger
    print('WORKER_READY',flush=True)
    for line in sys.stdin:
        message=json.loads(line)
        key=message['id']
        response={'id':key,'code':2}
        try:
            with scope(message['trace_id']):
                event('flight.worker.accepted',execution_mode=mode,worker_reused=True)
                runner=(FlightRunner if mode=='flight' else SimulationRunner)(message['payload'])
                response.update(result=runner.run(),code=0)
        except Exception as error:
            response['error']=str(error)
        finally:
            if runner is not None:runner.close()
            runner=None
            print('BASIC_TASK_END '+key,file=sys.stderr,flush=True)
        print(json.dumps(response,ensure_ascii=False),flush=True)
        if stopping:return 0
    return 0

if __name__=='__main__':raise SystemExit(main())
