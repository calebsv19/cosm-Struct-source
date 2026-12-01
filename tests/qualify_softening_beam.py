"""Independent bending-section continuum/quadrature, unloading, energy and MCP."""
import argparse,copy,json,math,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import Refusal,encode,decode
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);app=Workbench(a.output,a.binary);checks=0

def check(v):
 global checks
 checks+=1;assert v

def near(x,y,tol=1e-8):check(abs(x-y)<=tol+2e-8*abs(y))
def author(scene,name):
 path='experiments/'+name+'.json';app.execute('author_experiment',dict(path=path,scene=scene,request_id=name));return path

def run(path,history):return app.execute('run_softening_beam_experiment',dict(path=path,history=history))
s=decode((ROOT/'examples/softening_beam.json').read_bytes());path=author(s,'beam');g=s['geometry'];L,b,h,n=g['length_m'],g['width_m'],g['depth_m'],g['fibers'];E,Y,H=[s['material_profiles'][0]['properties'][k] for k in ['youngs_modulus_pa','yield_stress_pa','hardening_modulus_pa']];q=s['damage']['initiation_plastic_strain'];G=s['damage']['fracture_energy_j_m2'];s0=Y+H*q;e0=q+s0/E;ef=q+2*G/(L*s0);area=b*h/n
history=[s['controls']['maximum_sag_m']*i/60 for i in range(61)];result=run(path,history+['release']);rows=result['frames'];work=old_m=old_s=0
for sag,r in zip(history,rows):
 k=8*sag/(L*L);moment=elastic=hardening=plastic=damage=0
 for f in range(n):
  y=h*((f+.5)/n-.5);strain=abs(y)*k;p=min(q,max(0,(E*strain-Y)/(E+H)))
  stress=E*strain if strain<=Y/E else E*(Y+H*strain)/(E+H) if strain<=e0 else s0*(ef-strain)/(ef-e0);d=0 if strain<=e0 else 1-stress/(E*(strain-q));df=0 if strain<=e0 else G/L*(strain-e0)/(ef-e0);moment+=area*abs(y)*stress;elastic+=area*L*.5*stress*(strain-p);hardening+=area*L*.5*H*p*p;plastic+=area*L*Y*p;damage+=area*L*df
  v=r['material'][f];near(v['damage'],d,1e-12);near(v['stress_pa'],(-1 if y>0 else 1)*stress,1e-4);near(v['plastic_strain'],(-1 if y>0 else 1)*p,1e-12)
 near(r['moment_nm'],moment,1e-6);near(r['elastic_energy_j'],elastic);near(r['hardening_energy_j'],hardening);near(r['plastic_dissipation_j'],plastic);near(r['damage_dissipation_j'],damage);near(r['internal_work_j'],elastic+hardening+plastic+damage);near(r['residual_n'],0,1e-7);near(r['reaction'][2]+r['reaction'][5],0,1e-7);near(r['displacement'][2],-4*sag/L,1e-14);near(r['control_reaction_n'],8*moment/L,1e-6);check(r['axial_tangent_n']>0);work+=4/L*(moment+old_m)*(sag-old_s);old_m,old_s=moment,sag
peak=max(r['moment_nm'] for r in rows[:-1]);check(rows[-2]['moment_nm']<.7*peak);check(abs(work/rows[-2]['internal_work_j']-1)<.001)
last,release=rows[-2:];near(release['moment_nm'],0,1e-6);check(0<release['sag_m']<last['sag_m']);near(release['peak_damage'],last['peak_damage']);near(release['damage_dissipation_j'],last['damage_dissipation_j']);near(release['plastic_dissipation_j'],last['plastic_dissipation_j'])
num=den=0
for f,v in enumerate(last['material'][:n]):
 y=abs(v['fiber_y_m']);stiff=area*E*(1-v['damage']);num+=stiff*y*abs(v['plastic_strain']);den+=stiff*y*y
near(release['sag_m'],num/den*L*L/8,1e-14)
# Exact continuum integration of y*sigma(y), independent of fiber sampling.
ref_sag=.0008;k=8*ref_sag/(L*L);yy=min(h/2,Y/E/k);y0=min(h/2,e0/k);top=h/2
continuum=2*b*(E*k*yy**3/3+E/(E+H)*(Y*(y0*y0-yy*yy)/2+H*k*(y0**3-yy**3)/3)+s0/(ef-e0)*(ef*(top*top-y0*y0)/2-k*(top**3-y0**3)/3))
refinement=[]
for nf in [4,8,16]:
 doc=copy.deepcopy(s);doc['geometry']['fibers']=nf;p=author(doc,'fibers-'+str(nf));r=run(p,[ref_sag])['frames'][-1];error=abs(r['moment_nm']/continuum-1);refinement.append(dict(fibers=nf,error=error));check(error<.2)
try:run('experiments/fibers-8.json',[.001])
except Refusal:check(True)
else:raise AssertionError('Lost free axial stiffness accepted')
check(refinement[-1]['error']<.01 and refinement[-1]['error']<refinement[0]['error'])
# Repeat virgin replay and invalid admission must not alter a later valid run.
check(run(path,history+['release'])==result)
for bad in [[],[True],[None],[-1],[.002],[0]*65,[{},0],['unknown']]:
 try:run(path,bad)
 except Refusal:check(True)
 else:raise AssertionError('Invalid beam history accepted')
for i in range(8):
 bad=copy.deepcopy(s)
 if i==0:bad['geometry']['fibers']=3
 elif i==1:bad['geometry']['depth_m']=1
 elif i==2:bad['damage']['source']=''
 elif i==3:bad['controls']['maximum_sag_m']=.1
 elif i==4:bad['damage']['fracture_energy_j_m2']=100
 elif i==5:bad['material_assignments'][0]['target']='coupon'
 elif i==6:bad['geometry']['unknown']=1
 else:bad['damage']['fracture_energy_j_m2']=1e10
 p='bad-'+str(i)+'.json';(a.output/p).write_bytes(encode(bad))
 try:app.execute('run_softening_beam_experiment',dict(path=p,history=[0]))
 except Refusal:check(True)
 else:raise AssertionError('Bad model accepted')
args=dict(path=path,history=[0,.0005,.001,'release']);expected=app.execute('run_softening_beam_experiment',args);messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='beam',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/list',params={}),dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name='run_softening_beam_experiment',arguments=args))]
p=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=b''.join(encode(v) for v in messages),capture_output=True);check(p.returncode==0);responses=[decode(x) for x in p.stdout.splitlines()];tool=next(t for t in responses[-2]['result']['tools'] if t['name']=='run_softening_beam_experiment');check(tool['inputSchema']['properties']['history']['maxItems']==64);check(responses[-1]['result']['structuredContent']==expected)
(a.output/'history.json').write_bytes(encode(result));report=dict(status='passed',checks=checks,peak_moment_nm=peak,final_moment_nm=last['moment_nm'],damage=last['peak_damage'],residual_sag_m=release['sag_m'],continuum_reference_sag_m=ref_sag,continuum_reference_moment_nm=continuum,section_refinement=refinement);(a.output/'qualification.json').write_bytes(encode(report));print(json.dumps(report))
