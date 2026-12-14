"""Small diagnostic snapshots, outside any flight control decision."""
import os
from pathlib import Path
import platform


def snapshot():
    result={'load_average':list(os.getloadavg())}
    try:
        values={line.split(':',1)[0]:line.split(':',1)[1].strip()
                for line in Path('/proc/meminfo').read_text().splitlines()}
        result['memory_available_kb']=int(values['MemAvailable'].split()[0])
    except (OSError,ValueError,KeyError):pass
    readings={}
    for path in Path('/sys/class/thermal').glob('thermal_zone*/temp'):
        try:readings[path.parent.name]=int(path.read_text().strip())/1000
        except (OSError,ValueError):pass
    if readings:result['temperature_c']=readings
    for name,path in [('cpu_frequency_khz','/sys/devices/system/cpu/cpufreq/policy0/scaling_cur_freq'),
                      ('gpu_load_raw','/sys/devices/platform/17000000.gpu/load')]:
        try:result[name]=int(Path(path).read_text().strip())
        except (OSError,ValueError):pass
    return result


def versions():
    result={'python':platform.python_version(),'kernel':platform.release(),'trace_schema':1}
    try:
        import json
        result['deployment']=json.loads(Path('/workspace/m400/app/deployment/build-info.json').read_text())
    except (OSError,ValueError):pass
    return result
