"""Independent frame history, analytical sharing, covariance and MCP qualification."""
import argparse,copy,json,math,subprocess,sys
from pathlib import Path
import numpy as np
from plastic_frame_reference import reference
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import Refusal,encode,decode
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);app=Workbench(a.output,a.binary);checks=0

def check(value):
 global checks
 checks+=1;assert value

def near(x,y,relative=2e-5,absolute=1e-7):check(bool(np.all(np.abs(np.array(x)-y)<=absolute+relative*np.abs(y))))
def run(scene,factors,name='case'):
 (a.output/(name+'.json')).write_bytes(encode(scene));return app.execute('run_plastic_frame_experiment',dict(path=name+'.json',factors=factors))
s=decode((ROOT/'examples/plastic_frame_portal.json').read_bytes());factors=[0,.1,.4,.6,.7,.8,1,.8,.4,0,.3,.9,0];actual=run(s,factors);refs=reference(s,factors)
for f,r in zip(actual['frames'],refs):
 near(f['displacement'],r['u']);near(f['reaction'],r['reaction'],absolute=.04)
 for k,v in [('elastic_energy_j','elastic'),('hardening_energy_j','hardening'),('dissipation_j','dissipation')]:near(f[k],r[v],absolute=2e-5)
 pts=[p for m in f['members'] for p in m['material_points']]
 near([p['stress_pa'] for p in pts],r['stress'],absolute=150);near([p['plastic_strain'] for p in pts],r['p'],absolute=3e-9);near([p['accumulated_plastic_strain'] for p in pts],r['q'],absolute=3e-9);check(f['force_balance_n']<.01 and f['moment_balance_nm']<.01)
lo,hi,last=actual['frames'][1],actual['frames'][6],actual['frames'][-1];share0=-lo['reaction'][3]/2500;share1=-hi['reaction'][3]/25000;check(share1>share0+.02);check(any(m['max_accumulated_plastic_strain']>1e-5 for m in hi['members'] if m['id'].startswith('left')));check(all(m['max_accumulated_plastic_strain']==0 for m in hi['members'] if not m['id'].startswith('left')));check(last['displacement'][15]>.0005 and last['reaction'][0]>100 and last['reaction'][3]<-100)
# Rigid rotation/translation and permutation cannot change member physics.
r=copy.deepcopy(s);theta=.53;c=math.cos(theta);sn=math.sin(theta)
for n in r['nodes']:x,y=n['x_m'],n['y_m'];n['x_m']=10+c*x-sn*y;n['y_m']=-4+sn*x+c*y
for load in r['loads']:x,y=load['fx_n'],load['fy_n'];load['fx_n']=c*x-sn*y;load['fy_n']=sn*x+c*y
rot=run(r,factors,'rotated')
for f,g in zip(actual['frames'],rot['frames']):
 u=np.array(f['displacement']).reshape(-1,3);expected=u.copy();expected[:,0]=c*u[:,0]-sn*u[:,1];expected[:,1]=sn*u[:,0]+c*u[:,1];near(g['displacement'],expected.ravel(),absolute=1e-9)
 for m,n in zip(f['members'],g['members']):near(m['local_end_forces_n_nm'],n['local_end_forces_n_nm'],absolute=.002)
r=copy.deepcopy(s);r['nodes'].reverse();r['members'].reverse();r['material_assignments'].reverse();perm=run(r,factors,'permuted')
for f,g in zip(actual['frames'],perm['frames']):near(np.array(g['displacement']).reshape(-1,3)[::-1].ravel(),f['displacement'],absolute=1e-9)
# Exact parallel axial load-sharing and self-equilibrated residual forces.
b=copy.deepcopy(s);b['nodes']=[dict(id='a',x_m=0,y_m=0,fixed=[True]*3),dict(id='b',x_m=1,y_m=0,fixed=[False,True,True])];b['members']=[dict(id=k,node_a='a',node_b='b',width_m=.05,height_m=.1) for k in ('weak','strong')];b['material_profiles']=b['material_profiles'][:2];b['material_profiles'][0]['properties']['yield_stress_pa']=1e8;b['material_profiles'][1]['properties']['yield_stress_pa']=3e8;b['material_assignments']=[dict(target=k,profile=b['material_profiles'][i]['id']) for i,k in enumerate(('weak','strong'))];b['loads']=[dict(node='b',fx_n=1.4e6,fy_n=0,mz_nm=0)];br=run(b,[.1,1,0],'parallel')['frames'];E=2e11;H=5e9;Y=1e8;A=.005;Et=E*H/(E+H);eps=(1.4e6/A-E*Y/(E+H))/(E+Et);plastic=(E*eps-Y)/(E+H);near(br[1]['displacement'][3],eps,absolute=1e-12);near(br[1]['members'][0]['local_end_forces_n_nm'][3],A*(Et*eps+E*Y/(E+H)),absolute=1e-5);near(br[2]['displacement'][3],plastic/2,absolute=1e-12)
# Immutable authored JSON, native admission and refusals.
args=dict(path='experiments/portal.json',scene=s,request_id='portal');first=app.execute('author_experiment',args);check(app.execute('author_experiment',args)==first);check(decode((a.output/args['path']).read_bytes())==s);check(app.execute('validate_experiment',dict(path=args['path']))['scene_sha256']==first['scene_sha256'])
mutations=[lambda q:q['material_assignments'].pop(),lambda q:q['material_assignments'][0].update(profile='missing'),lambda q:q['material_assignments'][0].update(target='missing'),lambda q:q['material_assignments'].__setitem__(1,q['material_assignments'][0]),lambda q:q['members'][0].update(node_b='missing'),lambda q:q['members'][0].update(release=True),lambda q:q.update(temperature_k=400),lambda q:q.update(fracture=True),lambda q:q['material_profiles'][0]['properties'].update(yield_stress_pa=-1),lambda q:q['loads'][0].update(node='missing'),lambda q:[n.update(fixed=[False]*3) for n in q['nodes']],lambda q:q['controls'].update(load_factor=2)]
for i,mutate in enumerate(mutations):
 bad=copy.deepcopy(s);mutate(bad)
 try:app.execute('author_experiment',dict(path=f'experiments/bad{i}.json',scene=bad,request_id=f'bad{i}'))
 except Refusal:check(not (a.output/f'experiments/bad{i}.json').exists())
 else:raise AssertionError(('admitted',i))
for values in [[],[0]*65,[-1],[1.1],[True]]:
 try:run(s,values,'bad-factors')
 except Refusal:check(True)
 else:raise AssertionError(values)
args=dict(path='experiments/portal.json',factors=factors);expected=app.execute('run_plastic_frame_experiment',args);messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='frame',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/list',params={}),dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name='run_plastic_frame_experiment',arguments=args))];proc=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=b''.join(encode(v) for v in messages),capture_output=True);check(proc.returncode==0);responses=[json.loads(x) for x in proc.stdout.splitlines()];check(any(t['name']=='run_plastic_frame_experiment' for t in responses[-2]['result']['tools']));check(responses[-1]['result']['structuredContent']==expected)
report=dict(status='passed',checks=checks,elastic_right_share=share0,plastic_right_share=share1,residual_sway_m=last['displacement'][15],max_independent_gradient=max(r['gradient'] for r in refs));(a.output/'qualification.json').write_bytes(encode(report));print(json.dumps(report))
