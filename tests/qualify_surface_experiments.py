"""Surface mapping, force/moment conservation, symmetry, reference and MCP parity."""
import argparse,copy,json,math,subprocess,sys
from pathlib import Path
from surface_reference import reference
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.binary=a.binary.resolve();a.output.mkdir(parents=True,exist_ok=False);r=Path(__file__).resolve().parents[1];sys.path.insert(0,str(r/'tools'));from ss4.dispatch import Workbench
from ss4.contracts import Refusal
app=Workbench(a.output,a.binary);checks=0;refs=[]
def check(x):
 global checks
 checks+=1;assert x
def close(x,y,tol=1e-7):check(abs(x-y)<=tol+1e-6*abs(y))
s=json.loads((r/'examples/cabinet_base_experiment.json').read_text());args=dict(path='experiments/cabinet.json',scene=s,request_id='cabinet');receipt=app.execute('author_experiment',args);check(app.execute('author_experiment',args)==receipt)
def solve(x,y,force=200):return app.execute('solve_surface_experiment',dict(path=args['path'],force_n=force,x=x,y=y))
for x,y in [(0,0),(0,1),(1,0),(1,1),(.5,.5),(.2,.3),(.8,.7),(.3,.8),(.7,.2)]:
 v=solve(x,y);close(sum(a['fz_n'] for a in v['supports']),200,1e-5);close(sum(a['mx_origin_nm'] for a in v['supports']),200*v['load_y_m'],1e-5);close(sum(a['my_origin_nm'] for a in v['supports']),-200*v['load_x_m'],1e-5);close(v['pressure_pa'],-200/(.16*.12));check(v['force_balance_n']<1e-4 and v['moment_balance_nm']<1e-4);u0,v0,u1,v1=v['patch_uv'];check(0<=u0<u1<=1 and 0<=v0<v1<=1);close((u1-u0)*.9*(v1-v0)*.55,.16*.12);check(v['max_normal_stress_pa']>0 and v['max_nodal_displacement_m']>0)
 mirror=solve(1-x,1-y);close(v['strain_energy_j'],mirror['strain_energy_j']);close(v['max_nodal_displacement_m'],mirror['max_nodal_displacement_m']);close(v['max_normal_stress_pa'],mirror['max_normal_stress_pa'],1e-3)
 if (x,y) in [(.5,.5),(.2,.3)]:
  ref=reference(s,x,y,200);errors=[abs(n['w_m']-ref['evaluate'](n['x_m'],n['y_m'])) for n in v['nodes']];peak=max(abs(ref['evaluate'](n['x_m'],n['y_m'])) for n in v['nodes']);refs.append(dict(x=x,y=y,deflection_relative=max(errors)/peak,energy_relative=abs(v['strain_energy_j']/ref['energy']-1)))
# Refine the same centered footprint: independent continuum convergence.
for nx,ny in [(8,6),(12,8)]:
 finer=copy.deepcopy(s);finer['model']['panels'][0].update(divisions_x=nx,divisions_y=ny);path=f'experiments/refine{nx}.json';app.execute('author_experiment',dict(path=path,scene=finer,request_id=f'refine{nx}'));v=app.execute('solve_surface_experiment',dict(path=path,force_n=200,x=.5,y=.5));ref=reference(finer,.5,.5,200);peak=max(abs(ref['evaluate'](n['x_m'],n['y_m'])) for n in v['nodes']);err=max(abs(n['w_m']-ref['evaluate'](n['x_m'],n['y_m'])) for n in v['nodes'])/peak;refs.append(dict(nx=nx,ny=ny,deflection_relative=err,energy_relative=abs(v['strain_energy_j']/ref['energy']-1)))
print('reference errors',json.dumps(refs))
check(refs[-1]['deflection_relative']<.08 and refs[-1]['energy_relative']<.08);check(refs[-1]['deflection_relative']<refs[-2]['deflection_relative'])
a1=solve(.37,.62);a2=solve(.37,.62,400);close(a2['max_nodal_displacement_m'],2*a1['max_nodal_displacement_m']);close(a2['max_normal_stress_pa'],2*a1['max_normal_stress_pa'],1e-3);close(a2['strain_energy_j'],4*a1['strain_energy_j'])
zero=solve(.5,.5,0);check(zero['strain_energy_j']==0 and zero['max_nodal_displacement_m']==0)
# Crossing cell boundaries must not produce jumps in fixed-mesh pressure integration.
for x,y,dx,dy in [(.5,.4,1e-6,0),(.4,.5,0,1e-6),(.5,.5,1e-6,1e-6)]:
 lo=solve(x-dx,y-dy);hi=solve(x+dx,y+dy);close(lo['max_nodal_displacement_m'],hi['max_nodal_displacement_m'],1e-8);close(lo['strain_energy_j'],hi['strain_energy_j'],1e-5)
points=[dict(x=x,y=y) for x,y in [(0,0),(.5,.5),(1,1),(.2,.8)]];sweep=app.execute('record_surface_sweep',dict(path=args['path'],force_n=200,points=points,request_id='surface-grid'));check(len(sweep['samples'])==4);check(json.loads((a.output/'experiment_sweeps/surface-grid.json').read_text())==sweep)
for mutate in [lambda v:v['surface'].update(patch_size_m=[0,.1]),lambda v:v['surface'].update(patch_size_m=[2,.1]),lambda v:v['surface'].update(panel_id='missing'),lambda v:v['controls'].update(y=2),lambda v:v['controls'].update(x=-1),lambda v:v['model']['panels'][0].update(divisions_x=16,divisions_y=16),lambda v:v.update(extra=True)]:
 bad=copy.deepcopy(s);mutate(bad)
 try:app.execute('author_experiment',dict(path='experiments/bad.json',scene=bad,request_id='bad'));raise AssertionError('bad surface accepted')
 except Refusal:check(not (a.output/'experiments/bad.json').exists())
try:app.execute('solve_experiment',dict(path=args['path'],force_n=200,position=.5));raise AssertionError('wrong solver accepted')
except Refusal:check(True)
# Direct edit of thickness affects the next validated solve.
modified=copy.deepcopy(s);modified['model']['panels'][0]['thickness_m']*=1.2;(a.output/args['path']).write_text(json.dumps(modified));check(solve(.5,.5)['max_nodal_displacement_m']<receipt['validation']['max_nodal_displacement_m'])
messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='surface-acceptance',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized')]
for i,(name,arguments) in enumerate([('author_experiment',dict(path='experiments/mcp.json',scene=s,request_id='mcp')),('solve_surface_experiment',dict(path='experiments/mcp.json',force_n=200,x=.3,y=.7)),('record_surface_sweep',dict(path='experiments/mcp.json',force_n=200,points=points,request_id='mcp-grid'))],2):messages.append(dict(jsonrpc='2.0',id=i,method='tools/call',params=dict(name=name,arguments=arguments)))
run=subprocess.run([sys.executable,'-B',str(r/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=''.join(json.dumps(v)+'\n' for v in messages),capture_output=True,text=True,timeout=120);check(run.returncode==0);replies=[json.loads(v) for v in run.stdout.splitlines()];check(len(replies)==4 and all('error' not in v and not v.get('result',{}).get('isError',False) for v in replies));check(replies[2]['result']['structuredContent']['x']==.3 and replies[2]['result']['structuredContent']['y']==.7);(a.output/'mcp.json').write_text(json.dumps(replies,indent=2)+'\n')
report=dict(status='passed',checks=checks,references=refs,scope='Finite footprint integration and force/moment balance at corners/edges, symmetry, independent Navier-Mindlin continuum/refinement, scaling, continuity, refusal, direct edit and actual MCP author/solve/record');(a.output/'qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
