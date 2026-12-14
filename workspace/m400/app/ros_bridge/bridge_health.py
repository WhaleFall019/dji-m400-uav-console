"""Read a bounded-age heartbeat from the resident ROS bridge, without DDS probes."""
import json
import os
from pathlib import Path
from time import monotonic_ns
from uuid import uuid4

SCHEMA=1
MAX_AGE_NS=1500000000
try:BOOT_ID=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
except OSError:BOOT_ID='unknown'

def health_path(socket_path):return Path(str(socket_path)+'.ros-health.json')

class BridgeHeartbeat:
    def __init__(self,socket_path):
        self.path=health_path(socket_path)
        self.instance=uuid4().hex
    def publish(self,ready=True):
        data={'schema':SCHEMA,'boot_id':BOOT_ID,'pid':os.getpid(),'instance':self.instance,
              'mono_ns':monotonic_ns(),'ros2_ready':bool(ready),'bench_ros2_ready':False,
              'bench_voice_ros2_ready':bool(ready)}
        temporary=self.path.with_name(self.path.name+'.'+self.instance)
        try:
            temporary.write_text(json.dumps(data,separators=(',',':')))
            temporary.chmod(0o660)
            os.replace(temporary,self.path)
        except OSError:
            temporary.unlink(missing_ok=True)
    def close(self):
        try:
            if json.loads(self.path.read_text()).get('instance')==self.instance:self.path.unlink()
        except (OSError,ValueError):pass

def read_health(socket_path):
    unavailable={'ros2_ready':False,'bench_ros2_ready':False,'bench_voice_ros2_ready':False,
                 'ros_status_source':'resident_bridge','ros_status_age_ms':None}
    try:
        data=json.loads(health_path(socket_path).read_text())
        if not isinstance(data,dict):return unavailable
        stamp=data.get('mono_ns');pid=data.get('pid')
        if data.get('schema')!=SCHEMA or data.get('boot_id')!=BOOT_ID or type(stamp) is not int or type(pid) is not int or pid<=0:return unavailable
        age=monotonic_ns()-stamp
        if not 0<=age<=MAX_AGE_NS:return dict(unavailable,ros_status_age_ms=round(age/1e6,3))
        os.kill(pid,0)
        return {key:data.get(key) is True for key in ('ros2_ready','bench_ros2_ready','bench_voice_ros2_ready')}|{
            'ros_status_source':'resident_bridge','ros_status_age_ms':round(age/1e6,3)}
    except (OSError,ValueError,TypeError):return unavailable
