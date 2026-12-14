"""Observe first output token while preserving the complete model response."""
import json
from urllib.error import URLError
from diagnostics.trace import event


def consume(response):
    if 'text/event-stream' not in response.headers.get('Content-Type',''):
        value=json.load(response)
        event('model.token_timing_unavailable',reason='non_streaming_response')
        return value['choices'][0]['message']['content'],{k:value[k] for k in ('usage','timings') if k in value}
    content=[];metadata={};first=True;done=False;total=0
    for line in response:
        total+=len(line)
        if total>1024*1024:raise URLError('Model stream exceeded diagnostic limit')
        if not line.startswith(b'data:'):continue
        data=line[5:].strip()
        if data==b'[DONE]':done=True;break
        try:value=json.loads(data)
        except ValueError as error:raise URLError('Model stream contains invalid JSON') from error
        if value.get('error'):raise URLError('Model stream failed: '+str(value['error'])[:200])
        for choice in value.get('choices',[]):
            text=choice.get('delta',{}).get('content') or ''
            if text:
                if first:event('model.first_token');first=False
                content.append(text)
        for key in ('usage','timings'):
            if key in value:metadata[key]=value[key]
    if not done:raise URLError('Model stream ended before completion; partial plans are discarded')
    event('model.last_token',content_chars=sum(map(len,content)))
    return ''.join(content),metadata
