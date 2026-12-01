"""Explicit local native inspection session. Commands affect display only.
A timeout is uncertain: inspect/retry the same request identity, never a fresh ID.
"""
import time
from ss4.contracts import closed, identifier, require, decode, encode, HASH, Refusal


def read(ws, session_id):
    identifier(session_id)
    state = decode(ws.read(f'inspection_sessions/{session_id}/state.json', 65536))
    require(isinstance(state,dict) and state.get('schema') == 'structural_sim_thermal_session_v1' and
            state.get('session_id') == session_id and type(state.get('active')) is bool and
            isinstance(state.get('display'),dict) and
            type(state.get('revision')) is int and state['revision'] >= 0 and
            isinstance(state.get('content_sha256'),str) and HASH.fullmatch(state['content_sha256']) and
            state.get('display',{}).get('content_sha256') == state['content_sha256'],
            'Malformed native inspection state', 'corrupt_result')
    return state


def command(ws, session_id, request_id, expected_revision, content_sha256, command):
    identifier(session_id); identifier(request_id)
    require(type(expected_revision) is int and 0 <= expected_revision <= 9007199254740991,
            'Expected display revision must be a nonnegative integer')
    require(isinstance(content_sha256,str) and HASH.fullmatch(content_sha256), 'Expected content SHA256 required')
    require(isinstance(command,dict), 'Display command must be an object')
    request=dict(session_id=session_id,request_id=request_id,expected_revision=expected_revision,
                 content_sha256=content_sha256,command=command)
    raw=encode(request);require(len(raw)<=16384,'Display command exceeds16KiB','capacity')
    base=f'inspection_sessions/{session_id}'
    def reply():
        try: result=decode(ws.read(f'{base}/responses/{request_id}.json',65536))
        except Refusal as e:
            if e.status=='not_found':return None
            raise
        require(isinstance(result,dict),'Malformed native inspection reply','corrupt_result')
        require(isinstance(result.get('request_bytes'),str),'Reply lacks exact request-byte binding; historical reply cannot be safely replayed','unverifiable_reply')
        require(result['request_bytes']==raw.decode('utf-8'),'Request ID already binds different display command','conflict')
        require(result.get('status') in ('applied','refused') and type(result.get('revision')) is int and
                result['revision'] >= 0 and isinstance(result.get('display'),dict) and
                isinstance(result['display'].get('content_sha256'),str) and HASH.fullmatch(result['display']['content_sha256']) and
                (result['status']=='refused' or result['display']['content_sha256']==content_sha256),
                'Malformed native inspection reply','corrupt_result')
        return result
    existing=reply()
    if existing is not None:return existing
    state=read(ws,session_id);require(state['active'],'Selected native session is closed','closed')
    # Native owns revision/content admission. Refusal also receives an immutable reply.
    ws.ensure(base+'/pending.json',raw)
    deadline=time.monotonic()+5
    while time.monotonic()<deadline:
        result=reply()
        if result is not None:return result
        time.sleep(.05)
    raise Refusal('pending','Native reply is pending; reconcile/retry this same session and request ID')
