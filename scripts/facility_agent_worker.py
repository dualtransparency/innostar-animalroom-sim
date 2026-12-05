#!/usr/bin/env python3
"""Single bounded JSON job. Isolated Python process; no hardware interfaces."""
import json
from pathlib import Path
import sys


def main():
    raw=sys.stdin.buffer.read(131073)
    if len(raw)>131072:raise ValueError('Agent request exceeds 128 KiB')
    request=json.loads(raw)
    from facility_agent_memory import AgentMemory
    memory=None;memory_warning=''
    try:memory=AgentMemory()
    except Exception as exc:memory_warning='Task memory unavailable: '+type(exc).__name__
    try:
        if request.get('operation')=='record_outcome':
            if set(request)-{'operation','task_id','state','summary'}:
                raise ValueError('Unsupported outcome fields')
            accepted=memory is not None and memory.record_outcome(request.get('task_id',''),request.get('state',''),request.get('summary',''))
            result={'status':'recorded' if accepted else 'not_found','source':'local',
                    'hardware_execution_eligible':False,'physical_execution_performed':False}
        elif request.get('operation','plan')=='plan':
            from facility_agent_core import plan_task
            if memory is None:request=dict(request,allow_cloud=False)
            result=plan_task(request,memory=memory)
            if memory_warning:
                result['memory_warning']=memory_warning
                if result['status']!='planned':result['reason']='Task memory is unavailable. Exact local goals still work; cloud assistance waits for its persistent budget state.'
        else:raise ValueError('Unsupported worker operation')
    finally:
        if memory is not None:memory.close()
    print(json.dumps(result,ensure_ascii=False,allow_nan=False,separators=(',',':')))

if __name__=='__main__':
    try:main()
    except Exception as exc:
        print(json.dumps({'status':'error','source':'local','reason':'Agent worker failed: '+type(exc).__name__,
            'plan':None,'hardware_execution_eligible':False,'physical_execution_performed':False}))
        raise SystemExit(1)
