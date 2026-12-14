"""Correlate plan selection, cached RPC replies and native MOP exchanges."""
from contextlib import contextmanager
from contextvars import ContextVar
from time import monotonic_ns
from uuid import uuid4

from .trace import event,valid_id

_transport=ContextVar('delivery_transport',default={})


def metadata():return dict(_transport.get())


@contextmanager
def transport_scope(rpc_id='',exchange_id='',path=''):
    token=_transport.set({'rpc_id':valid_id(rpc_id),'exchange_id':valid_id(exchange_id),'path':path})
    try:yield
    finally:_transport.reset(token)


def references(body):
    if not isinstance(body,dict):return {}
    found={}
    for row in body.get('events',[]):
        if not isinstance(row,dict):continue
        task=row.get('voice_task') or row.get('transcript')
        if not isinstance(task,dict):continue
        tid=valid_id(task.get('trace_id'))
        if tid:
            found[tid]={'phase':task.get('phase','transcript'),'source':'events','sequence':row.get('sequence'),
                        'recording_id':task.get('recording_id')}
    task=body.get('current_voice_task')
    if isinstance(task,dict) and valid_id(task.get('trace_id')):
        found[task['trace_id']]={'phase':task.get('phase'),'source':'snapshot','recording_id':task.get('recording_id')}
    tid=valid_id(body.get('trace_id'))
    if tid and 'events' not in body:found.setdefault(tid,{'phase':'reply','source':'body'})
    return found


def selected(body,recording_id,after):
    refs=references(body)
    if not refs:return body
    now=monotonic_ns()
    delivery={'delivery_id':uuid4().hex,'selected_mono_ns':now,'trace_ids':list(refs)}
    body=dict(body,_delivery=delivery)
    for tid,detail in refs.items():
        event('plan.delivery.selected' if detail.get('phase')=='ready' else 'voice.delivery.selected',
              trace_id=tid,at_ns=now,**_transport.get(),**detail,delivery_id=delivery['delivery_id'],
              selection_recording_id=recording_id,after=after)
    return body


def record(stage,body,*,rpc_id='',exchange_id='',path='',**fields):
    refs=references(body)
    fallback=not refs
    if not refs and valid_id(rpc_id):refs={rpc_id:{'phase':'rpc_reply','source':'rpc'}}
    if not refs:return
    delivery=body.get('_delivery') or {}
    for tid,detail in refs.items():
        event(stage,trace_id=tid,task_file=not fallback,rpc_id=valid_id(rpc_id),exchange_id=valid_id(exchange_id),path=path,
              delivery_id=delivery.get('delivery_id'),selected_mono_ns=delivery.get('selected_mono_ns'),
              selection_age_ms=round((monotonic_ns()-delivery['selected_mono_ns'])/1e6,3)
                  if type(delivery.get('selected_mono_ns')) is int else None,
              **detail,**fields)
