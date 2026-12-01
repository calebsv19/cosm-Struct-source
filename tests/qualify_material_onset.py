"""Independent section inversion/statics, onset root and directional plate study."""
import argparse,copy,json,math,subprocess,sys
from pathlib import Path
import numpy as np
from plate_ritz_reference import coefficients
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import Refusal,encode
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);app=Workbench(a.output,a.binary);checks=0

def check(v):
 global checks
 checks+=1;assert v

def near(x,y,relative=2e-6,absolute=1e-10):check(bool(np.all(np.abs(np.array(x)-y)<=absolute+relative*np.abs(y))))
def save(s,name):path=name+'.json';(a.output/path).write_bytes(encode(s));return path

def beam(s,factors,name='beam'):return app.execute('run_material_beam_experiment',dict(path=save(s,name),factors=factors))
def section_reference(s,loads):
 g=s['geometry'];L=g['span_m'];ne=g['elements'];h=g['depth_m'];area=g['width_m']*h/16;profile=next(p for p in s['material_profiles'] if p['id']==s['material_assignments'][0]['profile'])['properties'];E,Y,H=[profile[k] for k in ('youngs_modulus_pa','yield_stress_pa','hardening_modulus_pa')];ys=np.array([h*((f+.5)/16-.5) for f in range(16)]);states=[(np.zeros(16),np.zeros(16)) for _ in range(2*ne)];frames=[]
 for force in loads:
  rows=[];elastic=hardening=diss=0;curv=[]
  for e in range(ne):
   for gpos in (.5-1/math.sqrt(12),.5+1/math.sqrt(12)):
    x=(e+gpos)*L/ne;oldp,oldq=states[2*e+len(curv)%2];moment=-force*(L-x)
    def evaluate(k):
     strain=-ys*k;trial=E*(strain-oldp);dp=np.maximum(0,np.abs(trial)-Y-H*oldq)/(E+H);stress=trial-E*np.sign(trial)*dp;return -area*(ys@stress),strain,stress,oldp+np.sign(trial)*dp,oldq+dp
    lo,hi=-.3,.3
    for _ in range(80):
     k=(lo+hi)/2
     if evaluate(k)[0]<moment:lo=k
     else:hi=k
    k=(lo+hi)/2;_,strain,stress,pn,qn=evaluate(k);curv.append(k);states[len(curv)-1]=(pn,qn);rows.extend(dict(strain=float(strain[f]),stress_pa=float(stress[f]),plastic_strain=float(pn[f]),accumulated_plastic_strain=float(qn[f])) for f in range(16));volume=area*L/ne/2;elastic+=volume*np.sum(stress**2/(2*E));hardening+=volume*np.sum(H*qn**2/2);diss+=volume*np.sum(Y*qn)
  u=np.zeros(3*(ne+1))
  for node in range(1,ne+1):
   for e in range(node):
    for j,t in enumerate((.5-1/math.sqrt(12),.5+1/math.sqrt(12))):x=(e+t)*L/ne;u[3*node+1]+=(node*L/ne-x)*curv[2*e+j]*L/ne/2;u[3*node+2]+=curv[2*e+j]*L/ne/2
  frames.append(dict(u=u,points=rows,elastic=elastic,hardening=hardening,dissipation=diss))
 return frames
thin=json.loads((ROOT/'examples/material_beam_thin.json').read_text());deep=json.loads((ROOT/'examples/material_beam_deep.json').read_text());onset=json.loads((ROOT/'examples/material_beam_onset.json').read_text());factors=[0,.1,.5,.8,1,.7,.3,0];results={}
for name,s in [('thin',thin),('deep',deep)]:
 r=beam(s,factors,name);refs=section_reference(s,[f*s['controls']['maximum_force_n'] for f in factors]);results[name]=r
 for frame,ref in zip(r['frames'],refs):
  near(frame['displacement'],ref['u']);pts=[p for m in frame['members'] for p in m['material_points']]
  for p,q in zip(pts,ref['points']):
   for k in q:near(p[k],q[k],absolute=.2 if k=='stress_pa' else 2e-11)
  near(frame['elastic_energy_j'],ref['elastic']);near(frame['hardening_energy_j'],ref['hardening']);near(frame['dissipation_j'],ref['dissipation']);check(frame['force_balance_n']<1e-5 and frame['moment_balance_nm']<1e-5)
 check(r['frames'][4]['assessment']['yielded']==(name=='thin'))
check(results['thin']['frames'][-1]['displacement'][-2]<-1e-4);near(results['deep']['frames'][-1]['displacement'][-2],0)
# Exact discrete-section first onset from statics; no global FE/Newton reuse.
qcrit=onset['damage_initiation']['threshold'];g=onset['geometry'];prop=onset['material_profiles'][0]['properties'];E,Y,H=[prop[k] for k in ('youngs_modulus_pa','yield_stress_pa','hardening_modulus_pa')];ys=np.array([g['depth_m']*((f+.5)/16-.5) for f in range(16)]);k=(Y+(E+H)*qcrit)/(E*max(ys));trial=E*np.abs(ys)*k;dp=np.maximum(0,trial-Y)/(E+H);stress=trial-E*dp;moment=g['width_m']*g['depth_m']/16*(np.abs(ys)@stress);station=g['span_m']/g['elements']*(.5-1/math.sqrt(12));critical=float(moment/(g['span_m']-station));r=beam(onset,[0,.25,.5,.75,1,1,1],'onset');f=r['frames'][-1];check(r['stopped_at_damage_initiation'] and r['unexecuted_commands']==2);near(f['load_factor']*18000,critical,absolute=.002);check(f['onset_event']['event_fraction']-f['onset_event']['safe_fraction']<=1e-7);check(qcrit<=f['onset_event']['accumulated_plastic_strain']<qcrit+1e-9);check(f['assessment']['governing_mode']=='nodal_deflection')
for elems in [2,4,8]:
 s=copy.deepcopy(onset);s['geometry']['elements']=elems;v=beam(s,[0,1],f'mesh{elems}')['frames'][-1];expected=moment/(g['span_m']-g['span_m']/elems*(.5-1/math.sqrt(12)));near(v['load_factor']*18000,expected,absolute=.002)
# Geometry/material edits have physical effects, and remain separate virgin setups.
s=copy.deepcopy(deep);s['geometry']['span_m']=1.5;v=beam(s,[.1],'long')['frames'][0];base=beam(deep,[.1],'short')['frames'][0];near(v['displacement'][-2]/base['displacement'][-2],1.5**3)
s=copy.deepcopy(deep);s['geometry']['width_m']*=2;near(beam(s,[.1],'wide')['frames'][0]['displacement'][-2],base['displacement'][-2]/2)
s=copy.deepcopy(deep);s['material_profiles'][0]['properties']['youngs_modulus_pa']*=2;near(beam(s,[.1],'stiff')['frames'][0]['displacement'][-2],base['displacement'][-2]/2)
# Orthotropic Mindlin/Navier finite-patch series in aligned material axes.
def panel_reference(s,force,x=.5,y=.5,order=45):
 m=s['model'];p=m['panels'][0];mat=s['material_profiles'][0];material=dict(id=mat['id'],**mat['properties']);D,S=coefficients(material,p['thickness_m'],p.get('material_angle_rad',0));a=m['nodes'][1]['x_m'];b=m['nodes'][3]['y_m'];pw,pd=s['surface']['patch_size_m'];x0=x*(a-pw);y0=y*(b-pd);pressure=-force/(pw*pd);terms=[]
 for i in range(1,order+1):
  kx=i*math.pi/a;ix=(math.cos(kx*x0)-math.cos(kx*(x0+pw)))/kx
  for j in range(1,order+1):
   ky=j*math.pi/b;iy=(math.cos(ky*y0)-math.cos(ky*(y0+pd)))/ky;B=np.array([[0,0,kx],[0,-ky,0],[0,kx,-ky]]);T=np.array([[kx,0,1],[ky,-1,0]]);K=B.T@D@B+T.T@S@T;q=4*pressure*ix*iy/(a*b);v=np.linalg.solve(K,np.array([q,0,0]));terms.append((kx,ky,v[0]))
 return lambda xx,yy:sum(w*math.sin(kx*xx)*math.sin(ky*yy) for kx,ky,w in terms)
panels={};errors=[]
for mm in [12,18,24]:
 s=json.loads((ROOT/f'examples/material_panel_{mm}.json').read_text());path=save(s,f'panel{mm}');v=app.execute('solve_surface_experiment',dict(path=path,force_n=200,x=.5,y=.5));panels[mm]=v;mat=s['material_profiles'][0]['properties'];o=mat['orthotropic'];peak=0
 for c in v['cells']:
  for p in c['points']:
   st=p['material_top_stress_pa'];sh=p['average_transverse_shear_pa'];values=[abs(st[0])/min(mat['allowable_tension_pa'],mat['allowable_compression_pa']),abs(st[1])/min(o['allowable_y_tension_pa'],o['allowable_y_compression_pa']),abs(st[2])/mat['allowable_shear_pa'],math.hypot(*sh)/mat['allowable_shear_pa']];near(p['allowable_utilization'],max(values));mode=values.index(max(values))+1;check(p['governing_limit_mode']==mode);peak=max(peak,max(values))
 near(v['limit_assessment']['material_allowable_ratio'],peak);near(v['limit_assessment']['thickness_m'],mm/1000);near(sum(x['fz_n'] for x in v['supports']),200,absolute=1e-4)
 # Compare on the supported12x8 live mesh; keep continuum tolerance explicit.
 ref0=panel_reference(s,200);expected0=[ref0(n['x_m'],n['y_m']) for n in v['nodes']];err0=max(abs(n['w_m']-w) for n,w in zip(v['nodes'],expected0))/max(map(abs,expected0));check(err0<.1);s['model']['panels'][0].update(divisions_x=12,divisions_y=8);fine=app.execute('solve_surface_experiment',dict(path=save(s,f'fine{mm}'),force_n=200,x=.5,y=.5));ref=panel_reference(s,200);expected=[ref(n['x_m'],n['y_m']) for n in fine['nodes']];err=max(abs(n['w_m']-w) for n,w in zip(fine['nodes'],expected))/max(map(abs,expected));check(err<.08 and err<err0);errors.append(dict(thickness_mm=mm,default_8x6_error=float(err0),refined_12x8_error=float(err)))
check(panels[12]['max_nodal_displacement_m']>panels[18]['max_nodal_displacement_m']>panels[24]['max_nodal_displacement_m'])
s=json.loads((ROOT/'examples/material_panel_18.json').read_text());s['model']['panels'][0]['material_angle_rad']=math.pi/2;rot=app.execute('solve_surface_experiment',dict(path=save(s,'grain90'),force_n=200,x=.5,y=.5));check(abs(rot['max_nodal_displacement_m']/panels[18]['max_nodal_displacement_m']-1)>.02)
# Strict author admission and no publication on refusal.
args=dict(path='experiments/steel.json',scene=onset,request_id='steel');receipt=app.execute('author_experiment',args);check(app.execute('author_experiment',args)==receipt)
mutations=[lambda s:s['geometry'].update(span_m=.1),lambda s:s['geometry'].update(depth_m=0),lambda s:s['geometry'].update(elements=3.5),lambda s:s['geometry'].update(fracture=True),lambda s:s['damage_initiation'].update(threshold=0),lambda s:s['damage_initiation'].update(criterion='snap'),lambda s:s['damage_initiation'].update(notes=''),lambda s:s['limits'].update(allowable_tension_pa=0),lambda s:s['controls'].update(maximum_force_n=0),lambda s:s['material_assignments'][0].update(profile='missing')]
for i,mutate in enumerate(mutations):
 s=copy.deepcopy(onset);mutate(s)
 try:app.execute('author_experiment',dict(path=f'experiments/bad{i}.json',scene=s,request_id=f'bad{i}'))
 except Refusal:check(not (a.output/f'experiments/bad{i}.json').exists())
 else:raise AssertionError(i)
for factors in [[],[0]*65,[True],[.5,.4],[1.01],[-1]]:
 try:beam(onset,factors,'invalid')
 except Refusal:check(True)
 else:raise AssertionError(factors)
# Actual MCP author/run listing and ordered stop parity.
args=dict(path='experiments/steel.json',factors=[0,.5,1,1]);expected=app.execute('run_material_beam_experiment',args);messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='onset',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/list',params={}),dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name='run_material_beam_experiment',arguments=args))];p=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=b''.join(encode(v) for v in messages),capture_output=True);check(p.returncode==0);replies=[json.loads(x) for x in p.stdout.splitlines()];check(any(t['name']=='run_material_beam_experiment' for t in replies[-2]['result']['tools']));check(replies[-1]['result']['structuredContent']==expected)
report=dict(status='passed',checks=checks,critical_force_n=critical,thin_tip_m=results['thin']['frames'][4]['displacement'][-2],deep_tip_m=results['deep']['frames'][4]['displacement'][-2],thin_residual_m=results['thin']['frames'][-1]['displacement'][-2],panel_continuum=errors);(a.output/'qualification.json').write_bytes(encode(report));print(json.dumps(report))
