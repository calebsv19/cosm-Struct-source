"""SS6.7 selected macOS native RSS, admission and case-boundary cancellation."""
import argparse
import copy
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from unittest.mock import patch
from ss6_qualification_support import Qualification, ROOT
from membrane_qualification_models import tension
from plate_qualification_models import plate
from ss4.native import NativeSession
from ss4.contracts import encode,digest,Refusal
from ss4.storage import Workspace
from ss4.engine import run_study
from ss4.results import read_run
from ss4.dispatch import Workbench


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--binary',required=True);ap.add_argument('--output',required=True);ap.add_argument('--sanitized',action='store_true');args=ap.parse_args()
    if sys.platform!='darwin':raise SystemExit('Peak RSS contract is macOS-only; select a separately qualified host adapter')
    ceiling=(1024 if args.sanitized else 512)*1024*1024
    cancel_ceiling=30 if args.sanitized else 10
    with Qualification(args.binary,args.output,'SS6.7') as q:
        def measured(model,name,command='solve-static',status='ok'):
            path=q.root/'measure.json';path.write_bytes(encode(model));start=time.monotonic()
            helper='import json,resource,subprocess,sys; p=subprocess.run(sys.argv[1:],capture_output=True,text=True); print(json.dumps(dict(code=p.returncode,out=p.stdout,err=p.stderr,peak=resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss)))'
            p=subprocess.run([sys.executable,'-B','-c',helper,str(q.binary),'--input-root',str(q.root),command,str(path)],capture_output=True,text=True,check=True,timeout=60)
            measured=json.loads(p.stdout);peak=int(measured['peak']);q.check(peak>0,'macOS child RSS readback')
            elapsed=time.monotonic()-start
            data=json.loads(measured['out'] if measured['code']==0 else measured['err'])
            q.check(data['status']==status,(name,data));q.check(peak<=ceiling,'Selected native peak RSS ceiling')
            if status=='ok':q.check(data.get('scratch_bytes',0)<=128*1024*1024,'Estimated scratch cap')
            q.rows.append(dict(case=name,status=status,peak_rss_bytes=peak,rss_ceiling_bytes=ceiling,elapsed_s=elapsed,free_coordinates=data.get('free_coordinates'),scratch_bytes=data.get('scratch_bytes'),model_sha256=digest(encode(model))))
            return data
        for profile,author in [('membrane',tension),('plate',plate)]:
            for n in [8,16,32]:measured(author(n,n),profile+'_'+str(n))
            model=author(64,64);measured(model,profile+'_generated_cap','mesh-inspect','capacity')
            model=author(65,1);measured(model,profile+'_division_cap','validate','invalid_model')
        measured(plate(40,40),'plate_dense_scratch_cap',status='capacity')
        constraints=tension(44,44)
        constraints['regions'] += [dict(id='rigid'+str(i),panel='panel',edge=1,start=0,end=1,rigid=True) for i in range(64)]
        measured(constraints,'membrane_constraint_scratch_cap',status='capacity')
        rows=tension(1,64)
        rows['regions'] += [dict(id='rigid'+str(i),panel='panel',edge=1,start=0,end=1,rigid=True) for i in range(65)]
        measured(rows,'membrane_constraint_row_cap',status='capacity')
        measured(json.loads((ROOT/'examples/cantilever_nodal.json').read_text()),'frame_reference')
        model=tension();model['nodes'] += [dict(id='extra'+str(i),x_m=i,y_m=0) for i in range(125)]
        measured(model,'authored_node_cap','validate','capacity')
        q.refuse(plate(40,40),'persistent_capacity_refusal',['capacity'])
        q.solve(tension(),'persistent_recovery_after_capacity')
        q.rows.append(dict(case='capacity_then_successful_session_reuse'))
        ws=Workspace(q.root);ws.directory('models');raw=encode(plate(32,32));ws.publish('models/heavy.json',raw)
        def spec(rid,count):return dict(schema='structural_sim_study_v1',request_id=rid,failure_policy='stop',cases=[dict(id='c'+str(i),model_path='models/heavy.json',model_sha256=digest(raw),load_factor=1) for i in range(count)])
        try:run_study(ws,q.binary,encode(spec('over_cases',65)))
        except Refusal as error:q.check(error.status=='capacity','Study case capacity refusal')
        else:raise AssertionError('65-case study accepted')
        q.check(not (q.root/'runs/over_cases').exists(),'Over-cap study creates no run')
        q.rows.append(dict(case='study_case_capacity'))
        # Capture actual owned native PIDs in the real in-process worker path, without a ps census.
        children=[]
        class Tracked(NativeSession):
            def __init__(self,*a,**kw):super().__init__(*a,**kw);children.append(self.p)
        calls=0
        def cancel():
            nonlocal calls;calls+=1;return calls>1
        with patch('ss4.engine.NativeSession',Tracked):run=run_study(ws,q.binary,encode(spec('prefix',3)),cancel)
        q.check(run['status']=='cancelled' and len(run['completed_cases'])==1,'Deterministic accepted-prefix cancellation')
        q.check(all(p.poll() is not None for p in children),'Owned native children exited/reaped')
        base=q.root/'runs/prefix';saved={str(p):digest(p.read_bytes()) for p in base.rglob('*') if p.is_file()}
        q.check(run_study(ws,q.binary,encode(spec('prefix',3)))['replayed'],'Cancelled terminal replay')
        q.check(saved=={str(p):digest(p.read_bytes()) for p in base.rglob('*') if p.is_file()},'Replay preserves prefix bytes')
        q.check(not (base/'LOCK').exists(),'Case boundary releases owned lock')
        q.rows.append(dict(case='deterministic_prefix_replay_and_native_shutdown',native_pids=[p.pid for p in children]))
        # Real SIGINT/SIGTERM after at least one saved case; only the exact owned worker is signalled.
        sentinel=subprocess.Popen([sys.executable,'-c','import time; time.sleep(120)'])
        try:
            for sig in [signal.SIGINT,signal.SIGTERM,None]:
                rid='cancel_'+('request' if sig is None else str(int(sig)));study_path=q.root/(rid+'.json');study_path.write_bytes(encode(spec(rid,64)))
                worker=subprocess.Popen([str(q.binary.parent/'structural_sim_worker'),'--workspace',str(q.root),'--study',study_path.name],stdout=subprocess.PIPE,stderr=subprocess.PIPE,start_new_session=True)
                try:
                    deadline=time.monotonic()+30;directory=q.root/'runs'/rid
                    while not (directory/'cases/c0.json').exists() and worker.poll() is None and time.monotonic()<deadline:time.sleep(.01)
                    q.check(worker.poll() is None and (directory/'cases/c0.json').exists(),'Active worker has saved first case')
                    q.check((directory/'LOCK').read_text().strip()==str(worker.pid),'Exact worker ownership')
                    request_time=time.monotonic()
                    if sig is None:
                        request=Workbench(q.root,q.binary).execute('cancel_run',dict(request_id=rid))
                        q.check(request['status']=='cancellation_requested','Dispatcher cancellation intent')
                    else:worker.send_signal(sig)
                    out,err=worker.communicate(timeout=cancel_ceiling+10);latency=time.monotonic()-request_time
                    q.check(worker.returncode==4,(worker.returncode,err.decode()))
                    result=json.loads(out);q.check(result['status']=='cancelled' and 1<=len(result['completed_cases'])<64,'Signal cancels at next safe boundary')
                    q.check(latency<=cancel_ceiling,'Selected workload cancellation latency bound')
                    q.check(not (directory/'LOCK').exists(),'Signal releases lock')
                    q.check(read_run(ws,rid)['status']=='cancelled','Independent cancelled prefix read')
                    q.check(sentinel.poll() is None,'Unrelated owned sentinel remains alive')
                    output_bytes=sum(p.stat().st_size for p in (directory/'cases').glob('*.json'))
                    q.check(output_bytes<=128*1024*1024,'Published output budget')
                    if sig is None:
                        q.check(not Workbench(q.root,q.binary).execute('cancel_run',dict(request_id=rid))['cancellation_requested'],'Terminal cancel is a read-only no-op')
                    q.rows.append(dict(case='real_worker_cancellation',route='dispatcher' if sig is None else 'signal',signal=None if sig is None else int(sig),worker_pid=worker.pid,published_cases=len(result['completed_cases']),cancellation_latency_s=latency,cancellation_ceiling_s=cancel_ceiling,case_output_bytes=output_bytes,sentinel_preserved=True))
                finally:
                    if worker.poll() is None:worker.kill();worker.wait(timeout=10)
        finally:sentinel.terminate();sentinel.wait(timeout=10)
        q.publish(dict(measurement='fresh helper resource.getrusage(RUSAGE_CHILDREN) after exactly one native process; RSS is bytes on macOS',scope='selected workloads/host; scratch estimate is not peak RSS; no mid-solve interruption',sanitized=args.sanitized))


if __name__=='__main__':main()
