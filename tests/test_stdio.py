"""Real persistent agent and MCP subprocess workflows, refusals and numerical parity."""
import argparse
import copy
import json
import math
from pathlib import Path
import select
import subprocess
import tempfile


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--binary',type=Path,required=True)
    binary=parser.parse_args().binary.resolve();root=Path(__file__).resolve().parents[1]
    checks=0
    def equal(a,b):
        if isinstance(a,dict):assert a.keys()==b.keys();[equal(a[k],b[k]) for k in a]
        elif isinstance(a,list):assert len(a)==len(b);[equal(x,y) for x,y in zip(a,b)]
        elif isinstance(a,(int,float)) and not isinstance(a,bool):assert math.isclose(a,b,rel_tol=1e-12,abs_tol=1e-15),(a,b)
        else:assert a==b,(a,b)
    with tempfile.TemporaryDirectory(prefix='structural-stdio-') as name:
        directory=Path(name);model=json.loads((root/'examples/elastic_gravity_frame.json').read_text())
        path=directory/'frame.json';path.write_text(json.dumps(model));bad=directory/'bad.json';bad.write_text('{}')
        mechanism=copy.deepcopy(model);mechanism['supports']=[];free=directory/'free.json';free.write_text(json.dumps(mechanism))
        panel=directory/'panel.json';panel.write_bytes((root/'examples/membrane_tension.json').read_bytes())
        panel_free_model=json.loads(panel.read_text());panel_free_model['supports']=[];panel_free_model['region_supports']=[]
        panel_free=directory/'panel-free.json';panel_free.write_text(json.dumps(panel_free_model))
        overflow_model=json.loads(panel.read_text());overflow_model['loads'][0].update(kind='edge_line',components=[1e308,0,0,0,0,0]);overflow=directory/'overflow.json';overflow.write_text(json.dumps(overflow_model))
        plate=directory/'plate.json';plate.write_bytes((root/'examples/plate_2d.json').read_bytes())
        outside=directory.parent/(directory.name+'-outside.json');assert not outside.exists();outside.write_text(json.dumps(model))
        (directory/'escape.json').symlink_to(outside)
        try:
            cli=subprocess.run([str(binary),'--input-root',str(directory),'solve-static',str(path)],capture_output=True,text=True,check=True)
            ordinary=json.loads(cli.stdout)
            for mode in ['agent-stdio','mcp-stdio']:
                p=subprocess.Popen([str(binary),'--trace-lifecycle','--input-root',str(directory),mode],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
                serial=0
                def raw(line):
                    nonlocal checks
                    p.stdin.write(line+b'\n');p.stdin.flush()
                    assert select.select([p.stdout],[],[],10)[0],mode+' response timeout'
                    result=json.loads(p.stdout.readline());checks+=1;return result
                def rpc(method,params=None):
                    nonlocal serial
                    serial+=1;v={'jsonrpc':'2.0','id':serial,'method':method}
                    if params is not None:v['params']=params
                    return raw(json.dumps(v).encode())
                def notify(method,params=None):
                    v={'jsonrpc':'2.0','method':method}
                    if params is not None:v['params']=params
                    p.stdin.write(json.dumps(v).encode()+b'\n');p.stdin.flush()
                def call(command,args=None,ok=True):
                    nonlocal serial
                    args={} if args is None else args
                    if mode=='agent-stdio':
                        serial+=1;r=raw(json.dumps({'id':serial,'command':command,'arguments':args}).encode())
                        assert r['id']==serial and r['ok']==ok,r;return r['result'] if ok else r['error']
                    r=rpc('tools/call',{'name':command,'arguments':args})
                    assert 'result' in r and r['result']['isError']==(not ok),r
                    payload=r['result']['structuredContent'];assert json.loads(r['result']['content'][0]['text'])==payload
                    return payload
                if mode=='mcp-stdio':
                    assert rpc('tools/list')['error']['code']==-32002
                    assert rpc('ping')['result']=={}
                    init=rpc('initialize',{'protocolVersion':'2025-11-25','capabilities':{},'clientInfo':{'name':'test','version':'1'}})
                    assert init['result']['protocolVersion']=='2025-11-25'
                    assert rpc('tools/list')['error']['code']==-32002
                    notify('notifications/initialized')
                    tools=rpc('tools/list')['result']['tools'];assert {t['name'] for t in tools}=={'capabilities','session_state','inspect','validate','apply_model','solve_static','read_result','mesh_inspect','frame_operators','dynamic_baseline','transient_probe','dynamic_open','dynamic_read','dynamic_advance','dynamic_time','dynamic_restore','dynamic_close','spatial_inspect','spatial_validate','spatial_solve','scene_verify','experiment_solve','vibration_experiment_run','surface_experiment_solve','plastic_experiment_run','plastic_frame_experiment_run','softening_experiment_run','softening_beam_experiment_run','elastic_vibration_validate','elastic_vibration_run'}
                    assert all(t['inputSchema']['additionalProperties'] is False for t in tools)
                    assert rpc('tools/call',{'name':'unknown','arguments':{}})['error']['code']==-32602
                    assert rpc('tools/call',{'name':'solve_static','arguments':{'expected_revision':1.5}})['error']['code']==-32602
                    assert rpc('unsupported')['error']['code']==-32601
                assert call('session_state')=={'schema':'structural_sim_session_v1','revision':0,'has_model':False,'has_result':False}
                assert call('read_result',{'expected_revision':0},False)['status']=='invalid_argument'
                assert call('inspect',{'path':str(path)})['revision']==0
                assert call('validate',{'path':str(path)})['validation_scope']=='descriptors_only'
                assert call('session_state')['revision']==0
                assert call('capabilities')['mcp'] is True
                assert call('apply_model',{'path':str(path),'expected_revision':0})['revision']==1
                assert call('read_result',{'expected_revision':1},False)['status']=='result_unavailable'
                accepted=call('solve_static',{'expected_revision':1});equal(ordinary,accepted)
                assert call('read_result',{'expected_revision':1})==accepted
                assert call('apply_model',{'path':str(path),'expected_revision':0},False)['status']=='invalid_argument'
                assert call('apply_model',{'path':str(bad),'expected_revision':1},False)['status']=='invalid_model'
                assert call('solve_static',{'expected_revision':0},False)['status']=='invalid_argument'
                assert call('read_result',{'expected_revision':0},False)['status']=='invalid_argument'
                assert call('read_result',{'expected_revision':1})==accepted
                assert call('apply_model',{'path':'escape.json','expected_revision':1},False)['status']=='invalid_argument'
                assert call('session_state')['revision']==1
                raw(b'{bad JSON');raw(b'x'*(1024*1024+1))
                duplicate=b'{"id":1,"id":2,"command":"session_state","arguments":{}}' if mode=='agent-stdio' else b'{"jsonrpc":"2.0","id":1,"method":"ping","params":{"x":1,"x":2}}'
                raw(duplicate)
                assert call('read_result',{'expected_revision':1})==accepted
                if mode=='mcp-stdio':
                    notify('tools/call',{'name':'apply_model','arguments':{'path':str(free),'expected_revision':1}})
                    assert call('session_state')['revision']==1
                    assert rpc('tools/call',{'name':'apply_model','arguments':{'path':str(path),'expected_revision':9007199254740992}})['error']['code']==-32602
                else:
                    r=raw(b'{"id":9007199254740992,"command":"session_state","arguments":{}}');assert r['id'] is None and not r['ok']
                    r=raw(b'{"id":"fraction","command":"apply_model","arguments":{"path":"frame.json","expected_revision":0.5}}');assert not r['ok']
                second=call('solve_static',{'expected_revision':1});assert second['solve_sequence']==2
                assert call('apply_model',{'path':str(free),'expected_revision':1})['revision']==2
                assert call('read_result',{'expected_revision':2},False)['status']=='result_unavailable'
                assert call('solve_static',{'expected_revision':2},False)['status']=='underconstrained'
                assert call('session_state')['has_result'] is False
                assert call('apply_model',{'path':str(path),'expected_revision':2})['revision']==3
                accepted=call('solve_static',{'expected_revision':3});assert accepted['solve_sequence']==1
                assert accepted['input_fingerprint_fnv1a64']==ordinary['input_fingerprint_fnv1a64']
                mesh=call('mesh_inspect',{'path':str(panel)})
                assert call('session_state')['revision']==3
                assert call('apply_model',{'path':str(panel),'expected_revision':3})['revision']==4
                assert call('read_result',{'expected_revision':4},False)['status']=='result_unavailable'
                accepted=call('solve_static',{'expected_revision':4})
                assert accepted['schema']=='structural_sim_membrane_result_v1' and accepted['full_qualification'] is True
                panel_cli=json.loads(subprocess.run([str(binary),'--input-root',str(directory),'solve-static',str(panel)],capture_output=True,text=True,check=True).stdout)
                panel_cli['revision']=4;equal(panel_cli,accepted);equal(mesh,accepted['mesh'])
                assert call('session_state')['has_result'] is True
                assert call('read_result',{'expected_revision':4})==accepted
                assert call('apply_model',{'path':str(bad),'expected_revision':4},False)['status']=='invalid_model'
                assert call('solve_static',{'expected_revision':3},False)['status']=='invalid_argument'
                assert call('read_result',{'expected_revision':4})==accepted
                assert call('apply_model',{'path':str(panel_free),'expected_revision':4})['revision']==5
                assert call('solve_static',{'expected_revision':5},False)['status']=='underconstrained'
                assert call('session_state')['has_result'] is False
                assert call('apply_model',{'path':str(path),'expected_revision':5})['revision']==6
                assert call('solve_static',{'expected_revision':6})['checkpoint']=='SS1'
                assert call('apply_model',{'path':str(overflow),'expected_revision':6})['revision']==7
                diagnostic=call('solve_static',{'expected_revision':7},False);assert diagnostic['status']=='numerical_failure' and 'attempt' not in diagnostic
                assert call('session_state')['has_result'] is False
                assert call('apply_model',{'path':str(panel),'expected_revision':7})['revision']==8
                assert call('solve_static',{'expected_revision':8})['checkpoint']=='SS2'
                plate_mesh=call('mesh_inspect',{'path':str(plate)})
                assert call('session_state')['revision']==8
                assert call('apply_model',{'path':str(plate),'expected_revision':8})['revision']==9
                assert call('read_result',{'expected_revision':9},False)['status']=='result_unavailable'
                plate_result=call('solve_static',{'expected_revision':9})
                assert plate_result['schema']=='structural_sim_plate_result_v1' and plate_result['full_qualification'] is True
                plate_cli=json.loads(subprocess.run([str(binary),'--input-root',str(directory),'solve-static',str(plate)],capture_output=True,text=True,check=True).stdout)
                plate_cli['revision']=9;equal(plate_result,plate_cli);equal(plate_mesh,plate_result['mesh'])
                assert call('read_result',{'expected_revision':9})==plate_result
                assert call('solve_static',{'expected_revision':8},False)['status']=='invalid_argument'
                assert call('read_result',{'expected_revision':9})==plate_result
                assert call('apply_model',{'path':str(panel),'expected_revision':9})['revision']==10
                assert call('solve_static',{'expected_revision':10})['checkpoint']=='SS2'
                p.stdin.close();assert p.wait(timeout=10)==0
                assert not p.stdout.read()
                assert p.stderr.read().decode().splitlines()==['structural_sim.stage='+s for s in ['bootstrap','config_load','state_seed','subsystems_init','runtime_start','run_loop','shutdown']]
        finally:
            outside.unlink(missing_ok=True)
    print('stdio: '+str(checks)+' persistent agent/MCP requests; revision/refusal/continuation/CLI parity/EOF gates pass')


if __name__=='__main__':main()
