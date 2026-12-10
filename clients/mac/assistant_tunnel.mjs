// Keep the already-authenticated Manifold SSH session and reverse status port
// usable across Assistant 2 restarts. This never stores or asks for passwords.
import {execFile} from 'node:child_process';
import fs from 'node:fs/promises';
import os from 'node:os';
import path from 'node:path';

const socket=path.join(os.homedir(),'.ssh/manifold3-192.168.77.2.sock');
const target='dji@192.168.77.2';
const statusPath=path.join(os.homedir(),'Library/Application Support/manifold-uav-console/tunnel-status.json');
let checking=false,lastReason='',lastLoginAttempt=0;
function run(args,timeout=4500){
 return new Promise(resolve=>execFile('/usr/bin/ssh',args,{timeout,maxBuffer:16384},(error,stdout,stderr)=>resolve({ok:!error,stdout,stderr})));
}
async function report(reason){
 const ready=reason==='ready';
 await fs.mkdir(path.dirname(statusPath),{recursive:true,mode:0o700});
 await fs.writeFile(statusPath,JSON.stringify({ready,reason,checked_at:new Date().toISOString()})+'\n',{mode:0o600});
 if(reason!==lastReason){console.log('Manifold simulator tunnel: '+reason);lastReason=reason;}
}
async function check(){
 if(checking)return;checking=true;
 try{
  let master=await run(['-S',socket,'-O','check',target],2000);
  if(!master.ok){
   if(Date.now()-lastLoginAttempt<30000){await report('ssh_auth_or_network_required');return;}
   lastLoginAttempt=Date.now();
   master=await run(['-MNf','-S',socket,'-o','BatchMode=yes','-o','ConnectTimeout=3',
      '-o','ControlPersist=8h','-o','ServerAliveInterval=15','-o','ServerAliveCountMax=3',target],5000);
   if(!master.ok){await report(/permission denied/i.test(master.stderr)?'ssh_auth_required':'ssh_network_unavailable');return;}
  }
  let local;
  try{local=await (await fetch('http://127.0.0.1:18106/state',{signal:AbortSignal.timeout(1500)})).json();}
  catch{await report('mac_bridge_starting');return;}
  const python="import json,urllib.request;print(json.load(urllib.request.urlopen('http://127.0.0.1:18106/state',timeout=1)).get('service_id',''))";
  const command="python3 -c "+"'"+python.replaceAll("'","'\\''")+"'";
  const remote=await run(['-S',socket,'-o','BatchMode=yes','-o','ConnectTimeout=3',target,command],4000);
  if(!remote.ok||remote.stdout.trim()!==local.service_id){
   await run(['-S',socket,'-O','cancel','-R','127.0.0.1:18106:127.0.0.1:18106',target],2000);
   const forward=await run(['-S',socket,'-O','forward','-R','127.0.0.1:18106:127.0.0.1:18106',target],3000);
   if(!forward.ok){await report('reverse_forward_unavailable');return;}
  }
  // The recurring authenticated health request also prevents an idle master
  // from reaching ControlPersist's inactivity timeout while this service runs.
  await report('ready');
 }catch{await report('reconnecting');}
 finally{checking=false;}
}
await check();setInterval(check,5000);
