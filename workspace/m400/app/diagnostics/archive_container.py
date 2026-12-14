"""Export container output before deletion; never delete a container itself."""
import argparse
from datetime import datetime,timezone
import json
import os
from pathlib import Path
import re
import subprocess


def archive(container,directory,reason,new_device=''):
    if not re.fullmatch('[A-Za-z0-9][A-Za-z0-9_.-]{0,100}',container):raise ValueError('invalid container name')
    directory.mkdir(parents=True,exist_ok=True)
    info=json.loads(subprocess.check_output(['box-inspect',container],text=True,timeout=10))[0]
    identifier=info['Id'];name=container+'-'+identifier[:12]
    target=directory/(name+'.log');temporary=directory/(name+'.tmp')
    try:
        fd=os.open(temporary,os.O_CREAT|os.O_TRUNC|os.O_WRONLY,0o600)
        with os.fdopen(fd,'wb') as output:
            subprocess.run(['box-logs','--tail','0',container],stdout=output,stderr=subprocess.PIPE,timeout=40,check=True)
            output.flush();os.fsync(output.fileno())
        os.replace(temporary,target)
        record={'ts':datetime.now(timezone.utc).isoformat(),'reason':reason,'container':container,'container_id':identifier,
                'created':info.get('Created'),'new_device':new_device,
                'old_devices':[x.get('PathOnHost') for x in info.get('HostConfig',{}).get('Devices',[])],
                'log_config':info.get('HostConfig',{}).get('LogConfig'),'saved_log':str(target),'bytes':target.stat().st_size}
        (directory/(name+'.json')).write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n')
        history=directory.parent/'container-history.jsonl'
        with history.open('a') as output:
            output.write(json.dumps(record,ensure_ascii=False)+'\n');output.flush();os.fsync(output.fileno())
        for stale in sorted(directory.glob('*.log'),key=lambda p:p.stat().st_mtime,reverse=True)[20:]:
            stale.unlink(missing_ok=True);stale.with_suffix('.json').unlink(missing_ok=True)
        return record
    except Exception:
        temporary.unlink(missing_ok=True)
        raise


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('container');p.add_argument('--dir',required=True,type=Path)
    p.add_argument('--reason',default='container_rebuild');p.add_argument('--new-device',default='')
    args=p.parse_args()
    print(json.dumps(archive(args.container,args.dir,args.reason,args.new_device),ensure_ascii=False))


if __name__=='__main__':main()
