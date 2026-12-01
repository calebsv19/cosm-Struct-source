"""SS6.9 real MCP author/run, worker, offline reader and GUI adapter parity."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import select
import subprocess
import sys
import tempfile

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.contracts import encode,digest
from ss4.native import NativeSession,identity
from ss4.storage import Workspace
from ss4.results import read_case


def main():
    p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();out=a.output.resolve();out.mkdir(parents=True,exist_ok=False);workspace=out/'workspace';workspace.mkdir();binary=a.binary.resolve();native=identity(binary);checks=0;rows=[]
    def check(v,message):
        nonlocal checks;checks+=1;assert v,message
    process=subprocess.Popen([str(binary.parent/'structural_sim_workbench'),'--workspace',str(workspace),'mcp-stdio'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
    serial=0
    def rpc(method,params):
        nonlocal serial;serial+=1;process.stdin.write(encode(dict(jsonrpc='2.0',id=serial,method=method,params=params)));process.stdin.flush();check(select.select([process.stdout],[],[],120)[0],'MCP timeout');reply=json.loads(process.stdout.readline());check(reply['id']==serial and 'error' not in reply,reply);return reply['result']
    def call(name,args):
        reply=rpc('tools/call',dict(name=name,arguments=args));check(not reply['isError'],reply);return reply['structuredContent']
    try:
        rpc('initialize',dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='SS6 qualification',version='1')))
        process.stdin.write(encode(dict(jsonrpc='2.0',method='notifications/initialized')));process.stdin.flush();tools=rpc('tools/list',{});check(any(t['name']=='read_field_region' for t in tools['tools']),'Current region tool advertised')
        for profile,filename in [('frame','uniform_supported_span.json'),('membrane','ss6_membrane_three_panel.json'),('plate','ss6_connected_plate_patch.json')]:
            model=json.loads((ROOT/'examples'/filename).read_text());auth=call('author_model',dict(path='models/'+profile+'.json',model=model,request_id=profile+'_author'))
            spec=dict(schema='structural_sim_study_v1',request_id=profile,failure_policy='stop',cases=[dict(id='base',model_path=auth['path'],model_sha256=auth['model_sha256'],load_factor=1),dict(id='double',model_path=auth['path'],model_sha256=auth['model_sha256'],load_factor=2)])
            path=workspace/(profile+'.json');path.write_bytes(encode(spec));call('validate_study',dict(path=path.name));run=call('run_study',dict(path=path.name));check(run['status']=='completed','MCP run completed')
            adapter=json.loads(subprocess.check_output([sys.executable,'-B',str(ROOT/'tools/gui_study.py'),'--workspace',str(workspace),'--native',str(binary),'--operation','read','--subject',profile]))
            check(adapter==call('read_study_inspection',dict(request_id=profile)),'GUI adapter and MCP frozen bundle parity')
            (out/(profile+'-bundle.json')).write_bytes(encode(adapter))
            worker_spec=copy.deepcopy(spec);worker_spec['request_id']=profile+'_worker';wp=workspace/(profile+'_worker.json');wp.write_bytes(encode(worker_spec))
            result=json.loads(subprocess.check_output([str(binary.parent/'structural_sim_worker'),'--workspace',str(workspace),'--study',wp.name],timeout=120));check(result['status']=='completed','Worker completed')
            for case in ['base','double']:
                record=call('read_case',dict(request_id=profile,case_id=case));worker=call('read_case',dict(request_id=profile+'_worker',case_id=case));check(record['result']==worker['result'],'MCP/worker exact numerical parity')
                ws=Workspace(workspace)
                with NativeSession(binary,workspace) as session:direct=session.solve(workspace/'runs'/profile/'inputs'/(case+'.json'))
                # New sessions have sequence/revision1; study case2 has2. Other copied numeric fields are exact.
                clean=lambda r:{k:v for k,v in r.items() if k not in ('model_revision','revision','solve_sequence')}
                check(clean(record['result'])==clean(direct),'Native/session exact parity')
                rows.append(dict(profile=profile,case=case,result_sha256=digest(encode(clean(direct))),summary=record['summary']))
            comparison=call('compare_cases',dict(request_id=profile));check(abs(comparison['cases'][1]['displacement_ratio']-2)<1e-6,'Static load scale')
            before={str(p):digest(p.read_bytes()) for p in (workspace/'runs'/profile).rglob('*') if p.is_file()}
            check(call('run_study',dict(path=path.name))['replayed'],'Exact terminal replay')
            check(before=={str(p):digest(p.read_bytes()) for p in (workspace/'runs'/profile).rglob('*') if p.is_file()},'Replay preserves saved bytes')
            if profile!='frame':
                panel=model['panels'][0]['id'];quantity='stress_sx_sy_txy_pa' if profile=='membrane' else 'top_stress_pa'
                region=call('read_field_region',dict(request_id=profile,case_id='base',panel_id=panel,quantity=quantity,component=0,bounds=[0,0,1,1]));check(region['sample_count']>0 and not region['mesh_accuracy_verified'],'MCP raw regional inspection')
        # Offline reader path needs frozen inputs/results, never the live native binary.
        frozen=call('read_study_inspection',dict(request_id='plate'))
        offline=json.loads(subprocess.check_output([sys.executable,'-B',str(ROOT/'tools/gui_study.py'),'--workspace',str(workspace),'--native','/nonexistent/solver','--operation','read','--subject','plate']))
        check(offline==frozen,'No solver required by saved inspection')
    finally:
        process.stdin.close();process.wait(timeout=10);process.stdout.close();process.stderr.close()
    check(identity(binary)==native,'Source/binary identity stable')
    (out/'workflow.json').write_text(json.dumps(dict(schema='structural_sim_ss6_workflow_v1',scope='SS6.9',status='headless_parity_pass',ss6_qualified=False,checks=checks,native=native,cases=rows,workspace=str(workspace),native_gui_proof='required separately against this workspace'),indent=2)+'\n');print('SS6.9 headless workflow pass',checks,flush=True)


if __name__=='__main__':main()
