"""Read retained task timelines without confusing control, motion and completion."""
import argparse
from datetime import datetime,timedelta,timezone
import json
import os
from pathlib import Path
import re

PHASES=[('尾部静音与断句','speech.end','speech.segment_ready'),
        ('识别排队','speech.segment_ready','asr.start'),
        ('语音识别','asr.start','asr.end'),
        ('等待转写轮询','speech.transcript_ready','speech.poll_delivery'),
        ('转写交付至规划到达','speech.poll_delivery','plan.start'),
        ('模型规划与解析','plan.start','plan.end'),
        ('模型请求到首token','model.request','model.first_token'),
        ('首token到生成结束','model.first_token','model.last_token'),
        ('模型后状态检查与计划准备','plan.end','plan.admission'),
        ('规划回执及再次提交执行','plan.admission','flight.execute.start'),
        ('执行检查与启动进程','flight.execute.start','flight.process.import_start'),
        ('导入与ROS初始化','flight.process.import_start','ros.client.init.end'),
        ('ROS准备至发送目标','ros.client.init.end','ros.goal.send'),
        ('目标发送至原生提交','ros.goal.send','native.submit'),
        ('原生提交至控制指令','native.submit','native.first_command'),
        ('原生队列等待','native.queued','native.worker'),
        ('取得飞控控制权','native.worker','native.authority'),
        ('取权到首条控制指令','native.authority','native.first_command'),
        ('控制指令至观测运动','native.first_command','native.first_motion')]


def read_records(paths):
    records=[]
    for path in paths:
        if not path.is_file():continue
        for line in path.read_text(errors='replace').splitlines():
            try:records.append(json.loads(line))
            except ValueError:pass
    return records


def linked_records(paths,ids):
    """Stream rotated transport files, retaining only this task's exchanges."""
    found=[]
    for path in paths:
        if not path.is_file():continue
        with path.open(errors='replace') as stream:
            for line in stream:
                if not any(value in line for value in ids):continue
                try:row=json.loads(line)
                except ValueError:continue
                if any(row.get(k) in ids for k in ('trace_id','rpc_id','exchange_id','delivery_id')):found.append(row)
    return found


def load(directory,trace_id=None):
    if trace_id:
        if not isinstance(trace_id,str) or not re.fullmatch('[a-f0-9]{32}',trace_id):raise ValueError('任务编号必须是32位十六进制字符')
        records=read_records(directory.glob('tasks/*/'+trace_id+'.jsonl'))
        if records:
            related={v[k] for v in records for k in ('native_goal_id','audio_session_id') if v.get(k)}
            for value in related:
                if isinstance(value,str) and re.fullmatch('[a-f0-9]{32}',value):
                    records+=read_records(directory.glob('tasks/*/'+value+'.jsonl'))
            ids={v[k] for v in records for k in ('rpc_id','exchange_id','delivery_id')
                 if isinstance(v.get(k),str) and re.fullmatch('[a-f0-9]{32}',v[k])}
            if ids:records+=linked_records(list(directory.glob('events.jsonl*'))+list(directory.glob('mop-transport.jsonl*')),ids)
            seen=set();unique=[]
            for row in records:
                key=(row.get('stage'),row.get('trace_id'),row.get('mono_ns'),row.get('recorded_mono_ns'),row.get('exchange_id'))
                if key not in seen:seen.add(key);unique.append(row)
            return unique
    return read_records(directory.glob('events.jsonl*'))


def delivery_summary(events,related):
    ready=next((v for v in events if v['stage']=='voice.plan.ready'),None)
    selected=[v for v in events if v['stage']=='plan.delivery.selected']
    ready_ids={v.get('delivery_id') for v in selected if v.get('delivery_id')}
    rpc_ids={v.get('rpc_id') for v in events if v.get('delivery_id') in ready_ids and v.get('rpc_id')}
    ack=next((v for v in events if v['stage']=='rc.plan.delivery_ack'),{})
    hops=[v for v in related if v.get('delivery_id') in ready_ids or v.get('rpc_id') in rpc_ids
          or v.get('exchange_id')==ack.get('exchange_id') and ack.get('exchange_id')]
    hops.sort(key=lambda v:v.get('mono_ns',0))
    sends=[v for v in hops if v['stage']=='mop.exchange' and v.get('send_success') and v.get('send_end_mono_ns')]
    if ack.get('exchange_id'):sends=[v for v in sends if v.get('exchange_id')==ack['exchange_id']]
    # Pending replies do not contain the ready plan, even when they share an RPC ID.
    delivered_exchanges={v.get('exchange_id') for v in hops if v['stage']=='radio.reply.ready' and v.get('delivery_id') in ready_ids}
    sends=[v for v in sends if v.get('exchange_id') in delivered_exchanges]
    def delta(row,key='mono_ns'):
        return round((row[key]-ready['mono_ns'])/1e6,3) if ready and row and row.get(key,0)>=ready['mono_ns'] else None
    stages={v['stage'] for v in hops}
    required=['plan.delivery.selected','radio.worker.result','radio.reply.ready','radio.http.serialized','radio.http.write.end','mop.exchange']
    return {'ready_to_first_selection_ms':delta(selected[0] if selected else None),
            'ready_to_mop_send_end_ms':delta(sends[0] if sends else None,'send_end_mono_ns'),
            'acknowledged_exchange_id':ack.get('exchange_id'),
            'coverage':{stage:stage in stages for stage in required},
            'missing_stages':[stage for stage in required if stage not in stages],
            'rc_clock':'independent; receive/write/read/callback timestamps are retained in RC transport.jsonl',
            'one_way_network_ms':None,'one_way_network_note':'遥控器与妙算未同步单调时钟，不能直接相减；使用RPC往返与各端本地耗时。',
            'hops':[{k:v[k] for k in ('stage','mono_ns','rpc_id','exchange_id','delivery_id','phase','attempt','cache_hit','selection_age_ms',
                                      'queue_wait_ms','duration_ms','received_mono_ns','first_fragment_mono_ns','http_start_mono_ns','http_end_mono_ns',
                                      'encode_start_mono_ns','send_start_mono_ns','send_end_mono_ns','send_success') if k in v} for v in hops]}


def motion_control_summary(events):
    groups={}
    for row in events:
        if row.get('stage') not in {'motion.command','motion.command.result','motion.waypoint','motion.stop','motion.release','motion.finish','motion.mode','motion.authority','motion.no_progress'}:continue
        key=row.get('native_goal_id',row.get('trace_id'))
        groups.setdefault(key,[]).append(row)
    results=[]
    for key,rows in groups.items():
        samples=[v for v in rows if v['stage']=='motion.command']
        replies=[v for v in rows if v['stage']=='motion.command.result']
        stamps=sorted(v['mono_ns'] for v in samples)
        intervals=sorted((b-a)/1e6 for a,b in zip(stamps,stamps[1:]))
        errors=[{'stage':v['stage'],'sequence':v.get('sequence'),'sdk_return_code':v.get('sdk_return_code'),'mono_ns':v['mono_ns']}
                for v in rows if 'sdk_return_code' in v and v['sdk_return_code']!=0]
        results.append({'native_goal_id':key,'command_samples':len(samples),'result_samples':len(replies),
            'unpaired_commands':len({v.get('sequence') for v in samples}-{v.get('sequence') for v in replies}),
            'observed_hz':round((len(stamps)-1)/((stamps[-1]-stamps[0])/1e9),3) if len(stamps)>1 and stamps[-1]>stamps[0] else None,
            'tick_interval_p95_ms':round(intervals[min(len(intervals)-1,int(len(intervals)*.95))],3) if intervals else None,
            'tick_interval_max_ms':round(max(intervals),3) if intervals else None,
            'sdk_call_max_ms':max((v.get('sdk_call_ms',0) for v in replies),default=None),
            'velocity_unavailable_samples':sum(v.get('velocity_valid') is not True for v in samples),
            'sdk_errors':errors[:10],'sdk_error_count':len(errors),
            'log_queue_dropped':max((v.get('log_queue_dropped',0) for v in rows),default=0),
            'waypoints':[{'index':v.get('waypoint_index'),'mono_ns':v['mono_ns']} for v in rows if v['stage']=='motion.waypoint'],
            'control_releases':sum(v['stage']=='motion.release' for v in rows),
            'no_progress_aborts':[{k:v[k] for k in ('mono_ns','vertical_error_m','command_up_mps','actual_up_mps','progress_m','window_ms') if k in v}
                                  for v in rows if v['stage']=='motion.no_progress'],
            'raw_events':'Use --events for each 20 Hz command, measured velocity, mode and SDK return.'})
    return results


def summarize(records,trace_id,native_log=None,include_events=True):
    parent=[v for v in records if v.get('trace_id')==trace_id]
    ids={v['native_goal_id'] for v in parent if v.get('native_goal_id') and v['native_goal_id']!=trace_id}
    events=parent+[v for v in records if v.get('trace_id') in ids]
    if not events:raise ValueError('未找到该任务的日志')
    if len({v.get('boot_id') for v in events})>1:raise ValueError('任务跨系统启动，不能相减单调时钟')
    events.sort(key=lambda x:x.get('mono_ns',0))
    first={}
    for v in events:first.setdefault(v['stage'],v)
    if native_log and native_log.is_file() and 'native.first_command' not in first:
        for line in native_log.read_text(errors='replace').splitlines():
            m=re.search(r'ROS_MOTION_FIRST_COMMAND id=([a-f0-9]+).*?mono_ns=(\d+)',line)
            if m and m[1] in ids:
                first['native.first_command']={'mono_ns':int(m[2]),'stage':'native.first_command'};break
    observed=[v for v in events if v['stage']=='flight.motion_observed' or
              v['stage']=='native.first_motion' and v.get('observation_criterion')!='flight_status_airborne']
    motion=observed[0] if observed else None
    if motion:first['motion.observed']=motion
    phases=[]
    onboard = 'voice.plan.queued' in first
    timeline = list(PHASES)
    if onboard:
        timeline = [(label,a,b) for label,a,b in timeline if a != 'speech.poll_delivery']
        timeline.insert(3,('本机转写至规划开始','speech.transcript_ready','plan.start'))
        timeline.insert(4,('本机规划线程排队','voice.plan.queued','voice.plan.worker'))
    first_action=first.get('flight.step.start',{}).get('action')
    warm='ros.worker.reuse' in first
    if warm:
        timeline=[row for row in timeline if row[0] not in {'执行检查与启动进程','导入与ROS初始化'}]
        at=next((i for i,row in enumerate(timeline) if row[0]=='ROS准备至发送目标'),len(timeline))
        timeline[at:at]=[('执行入口至常驻进程接收','flight.execute.start','flight.worker.accepted'),
                        ('常驻进程检查至动作步骤','flight.worker.accepted','flight.step.start')]
    if first_action=='takeoff':
        replace={'ROS准备至发送目标','目标发送至原生提交','原生提交至控制指令'}
        timeline=[row for row in timeline if row[0] not in replace]
        at=next((i for i,row in enumerate(timeline) if row[0]=='原生队列等待'),len(timeline))
        timeline[at:at]=[('起飞步骤至原生排队','flight.step.start','native.queued'),
                        ('原生排队至起飞指令','native.queued','native.first_command')]
    elif first_action in {'land','return_home'}:
        timeline=[row for row in timeline if row[0] not in {'ROS准备至发送目标','目标发送至原生提交','原生提交至控制指令',
                  '原生队列等待','取得飞控控制权','取权到首条控制指令','控制指令至观测运动'}]
        timeline += [('降落步骤至服务回执','flight.step.start','ros.service.accepted'),
                     ('降落服务回执至观测运动','ros.service.accepted','motion.observed')]
    timeline=[(label,a,'motion.observed' if b=='native.first_motion' else b) for label,a,b in timeline]
    for label,a,b in timeline:
        duration=(first[b]['mono_ns']-first[a]['mono_ns'])/1e6 if a in first and b in first else None
        phases.append({'phase':label,'ms':round(duration,3) if duration is not None and duration>=0 else None,
                       'included_in':'界面交付（与本机规划并行）' if onboard and a=='speech.transcript_ready' and b=='speech.poll_delivery' else
                           '本机转写至规划开始' if a=='voice.plan.queued' else
                           '模型规划与解析' if a in {'model.request','model.first_token'} else
                           ('原生排队至起飞指令' if first_action=='takeoff' else '原生提交至控制指令')
                           if a in {'native.queued','native.worker','native.authority'} and label not in {'原生排队至起飞指令'} else None,
                       'status':'recorded' if duration is not None and duration>=0 else 'missing_or_not_applicable'})
    def elapsed(end):
        if 'speech.end' not in first or end not in first:return None
        value=(first[end]['mono_ns']-first['speech.end']['mono_ns'])/1e6
        return round(value,3) if value>=0 else None
    if 'voice.plan.waiting' in first:
        wait=first.get('voice.plan.promoted')
        phases.append({'phase':'等待上一任务完成','ms':round((wait['mono_ns']-first['voice.plan.waiting']['mono_ns'])/1e6,3) if wait else None,
                       'included_in':'本机转写至规划开始','status':'recorded' if wait else 'waiting_or_cancelled'})
    last=next((v for v in reversed(events) if v['stage'] in {'flight.execute.end','http.error','http.rejected','rc.voice_dropped','asr.error','speech.dropped','voice.plan.error','voice.plan.dropped','voice.plan.cancelled','voice.plan.waiting_cancelled'}
               and not str(v.get('path','')).startswith('/api/m400/diagnostics/')),None)
    audio_pipeline=None
    speech_end=first.get('speech.end',{})
    sample=speech_end.get('last_voiced_sample_index');rate=speech_end.get('sample_rate')
    if type(sample) is int and type(rate) is int and rate>0:
        source=[v for v in records if v['stage']=='audio.usb_delivery' and v.get('boot_id')==speech_end.get('boot_id')
                and v.get('audio_session_id')==speech_end.get('audio_session_id') and type(v.get('through_sample_index')) is int]
        if source:
            nearest=min(source,key=lambda x:abs(x['through_sample_index']-sample))
            if abs(nearest['through_sample_index']-sample)<=rate*2:
                estimated=nearest['mono_ns']-(nearest['through_sample_index']-sample)/rate*1e9
                audio_pipeline={'usb_completion_to_pcm_estimate_ms':round((speech_end['mono_ns']-estimated)/1e6,3),
                                'source_block_ms':round(nearest.get('block_samples',0)/rate*1000,3),
                                'clock':'sample_index_estimate','note':'不含Mic无线链路内部延迟；以USB完成和PCM接收位置估算，非硬件采样时钟同步。'}
    result={'trace_id':trace_id,'text':first.get('plan.start',first.get('speech.transcript_ready',{})).get('text'),
            'started_at':events[0].get('ts'),'build_id':events[0].get('build_id'),
            'source':first.get('plan.start',{}).get('source','voice' if 'speech.end' in first else 'text_or_other'),
            'transcript_ready_to_model_start_ms':round((first['plan.start']['mono_ns']-first['speech.transcript_ready']['mono_ns'])/1e6,3)
                if 'plan.start' in first and 'speech.transcript_ready' in first else None,
            'transcript_ready_to_model_request_ms':round((first['model.request']['mono_ns']-first['speech.transcript_ready']['mono_ns'])/1e6,3)
                if 'model.request' in first and 'speech.transcript_ready' in first else None,
            'outcome':last.get('outcome',last['stage']) if last else 'not_completed_or_preview_only',
            'speech_end_to_first_control_ms':elapsed('native.first_command'),
            'speech_end_to_first_motion_ms':round((motion['mono_ns']-first['speech.end']['mono_ns'])/1e6,3)
                if motion and 'speech.end' in first else None,
            'speech_end_to_execution_started_ms':elapsed('flight.step.start'),
            'speech_end_to_completed_ms':elapsed('flight.execute.end'),
            'phases':phases,'spans':[{k:v[k] for k in ('stage','duration_ms','step_index','path','outcome','attempt') if k in v}
                                     for v in events if 'duration_ms' in v],
            'rc_timing':[v.get('durations_ms') for v in events if v['stage']=='rc.timing'],
            'rc_transport':[v.get('client_points') for v in events if v['stage']=='rc.transport.attempt'],
            'native_goal_ids':sorted(ids),'event_count':len(events),
            'audio_pipeline':audio_pipeline,
            'motion_control':motion_control_summary(events),
            'takeoff_height_limit':{
                'sample_count':sum(v['stage']=='native.takeoff.height_limit' for v in events),
                'first_brake':next((v for v in events if v['stage']=='native.takeoff.height_limit' and v.get('brake_requested')),None),
                'last_sample':next((v for v in reversed(events) if v['stage']=='native.takeoff.height_limit'),None),
                'brake_rejections':sum(v['stage']=='native.takeoff.height_limit' and v.get('brake_requested') and v.get('brake_return')!=0 for v in events)},
            'takeoff_monitor':[{k:v for k,v in row.items() if k not in {'schema','build_id','boot_id','pid','component','recorded_mono_ns'}}
                               for row in events if row['stage'].startswith('flight.takeoff.') or row['stage']=='flight.guard.failed'],
            'voice_handoff':[{k:v for k,v in row.items() if k not in {'schema','build_id','boot_id','pid','component','recorded_mono_ns'}}
                              for row in events if row['stage'] in {'voice.plan.waiting','voice.plan.promoted','voice.plan.waiting_cancelled'}],
            'delivery':delivery_summary(events,records),
            'ros_worker_reused':any(v['stage']=='ros.worker.reuse' for v in events),
            'ros_initialization':[{k:v[k] for k in ('stage','duration_ms','mono_ns') if k in v}
                                  for v in events if v['stage'] in {'flight.process.spawn.end','ros.import.end','ros.node.init.end'}],
            'motion_observation_kind':motion.get('criterion',motion.get('observation_criterion',motion.get('kind'))) if motion else None,
            'takeoff_timing':{key:first[stage]['mono_ns'] for key,stage in [('airborne_mono_ns','native.airborne'),
                ('auto_finished_mono_ns','native.takeoff.auto_finished'),('native_complete_mono_ns','native.takeoff.complete'),
                ('height_continuation_mono_ns','flight.height_continuation')] if stage in first},
            'model_compute':[{k:v[k] for k in ('usage','timings') if k in v} for v in events if v['stage']=='model.compute'],
            'model_attempts':[{k:v[k] for k in ('attempt','retry','plan','analysis') if k in v} for v in events if v['stage']=='plan.attempt'],
            'admission':{k:first.get('plan.admission',{}).get(k) for k in ('executable','analysis','discarded_steps')},
            'last_error':last.get('error',last.get('reason')) if last else None,
            'native_telemetry':first.get('native.telemetry_snapshot',{}).get('state'),
            'note':'运动开始取自遥测阈值观察；控制指令、执行开始和完成分别计时。缺失阶段保留为空，不补猜测值。遥控器仅使用本机耗时。'}
    hops=result['delivery']['hops']
    if not include_events and len(hops)>24:
        result['delivery']['hops_omitted']=len(hops)-24
        result['delivery']['hops']=hops[:12]+hops[-12:]
    if include_events:result['events']=events
    return result


def list_tasks(directory,limit=10):
    paths=sorted(directory.glob('tasks/*/*.jsonl'),key=lambda p:p.stat().st_mtime,reverse=True)
    found=[];seen=set()
    for path in paths:
        if path.stem in seen:continue
        records=read_records([path])
        start=next((x for x in records if x['stage'] in {'plan.start','speech.start','speech.transcript_ready','asr.error','speech.dropped'}),None)
        if not start:continue
        text=next((x.get('text') for x in records if x['stage'] in {'plan.start','speech.transcript_ready'} and x.get('text')),None)
        seen.add(path.stem)
        found.append({'trace_id':path.stem,'text':text,'started_at':start.get('ts'),
                      'build_id':start.get('build_id')})
        if len(found)>=limit:break
    return found


def query(directory,trace_id=None,limit=10,list_only=False,include_events=False):
    if type(limit) is not int or not 1<=limit<=20:raise ValueError('查询数量范围为1–20')
    if list_only:return {'tasks':list_tasks(directory,limit)}
    if not trace_id:
        recent=list_tasks(directory,1)
        if not recent:return {'tasks':[],'reason':'尚无任务计时记录'}
        trace_id=recent[0]['trace_id']
    return summarize(load(directory,trace_id),trace_id,include_events=include_events)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--dir',type=Path,default=Path(os.environ.get('UAV_LOG_DIR','/workspace/m400/logs/runtime')))
    p.add_argument('--trace-id');p.add_argument('--list',action='store_true');p.add_argument('--limit',type=int,default=10)
    p.add_argument('--json',action='store_true');p.add_argument('--events',action='store_true')
    p.add_argument('--native-log',type=Path)
    args=p.parse_args()
    try:result=query(args.dir,args.trace_id,args.limit,args.list,args.events)
    except ValueError as error:raise SystemExit(str(error))
    if args.json:print(json.dumps(result,ensure_ascii=False,indent=2));return
    if 'tasks' in result:
        for row in result['tasks']:
            stamp=datetime.fromisoformat(row['started_at']).astimezone(timezone(timedelta(hours=8))).isoformat(timespec='seconds')
            print(stamp+'  '+row['trace_id']+'  '+str(row.get('text') or ''))
        if not result['tasks']:print(result.get('reason','尚无任务计时记录'))
        return
    print('任务 '+result['trace_id']+'  '+str(result.get('text') or ''))
    for row in result['phases']:print(('  ' if row.get('included_in') else '')+row['phase']+'：'+(str(row['ms'])+' ms' if row['ms'] is not None else '缺失或不适用'))
    for name,key in [('说话结束→首次控制指令','speech_end_to_first_control_ms'),('说话结束→首次观测运动','speech_end_to_first_motion_ms'),
                     ('说话结束→执行开始','speech_end_to_execution_started_ms'),('说话结束→任务完成','speech_end_to_completed_ms')]:
        print(name+'：'+(str(result[key])+' ms' if result[key] is not None else '缺失或不适用'))
    print('遥控器本地计时：'+json.dumps(result['rc_timing'],ensure_ascii=False))
    print('计划投递：'+json.dumps(result['delivery'],ensure_ascii=False))
    print('20Hz运动控制：'+json.dumps(result['motion_control'],ensure_ascii=False))
    print('ROS初始化：'+json.dumps(result['ros_initialization'],ensure_ascii=False))
    print('音频管道估算：'+json.dumps(result['audio_pipeline'],ensure_ascii=False))


if __name__=='__main__':main()
