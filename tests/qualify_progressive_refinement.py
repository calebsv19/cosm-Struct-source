"""Tick-resolved secondary trigger refinement and bounded two-stage convergence."""
import argparse,copy,json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import encode,decode
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);app=Workbench(a.output,a.binary);scene=decode((ROOT/'examples/progressive_frame.json').read_bytes());results=[]
for i,dt in enumerate([.001,.0005,.00025]):
 s=copy.deepcopy(scene);s['dynamics']['dt_s']=dt;s['dynamics']['duration_s']=1;path=f'dt{i}.json';(a.output/path).write_bytes(encode(s));r=app.execute('run_plastic_frame_experiment',dict(path=path,factors=[0,1]));samples=r['progressive_samples'];event=samples[-1]['events'][1];assert abs(event['tick']*dt-event['time_s'])<1e-12;results.append(dict(dt=dt,event_s=event['time_s'],final=samples[-1]['generalized_displacement'],kinetic=samples[-1]['kinetic_j'],energy_defect=samples[-1]['energy_balance_j']))
assert max(v['event_s'] for v in results)-min(v['event_s'] for v in results)<=.002
# Secondary release is a completed-tick event: only a dt-bounded timing claim.
delta=np.abs(np.array(results[0]['final'])-results[-1]['final']);assert max(delta[[6,7,9,10]])<3e-6;assert max(delta[[8,11,14,17]])<5e-5
assert abs(results[-1]['energy_defect'])<abs(results[0]['energy_defect'])
report=dict(status='passed',scope='secondary event sensitivity <=2ms over dt1/.5/.25ms; translation <=3um and rotation <=50urad at1s; no whole-cascade second-order event claim',results=results);(a.output/'qualification.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
