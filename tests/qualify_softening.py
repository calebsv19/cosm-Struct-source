"""Independent material backbone, work/energy, one-band reference and MCP parity."""
import argparse,copy,json,math,struct,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import Refusal,encode,decode
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);app=Workbench(a.output,a.binary);checks=0

def check(x):
 global checks
 checks+=1;assert x

def near(x,y,tol=1e-7):check(abs(x-y)<=tol+2e-8*abs(y))
def put(scene,name):path='experiments/'+name+'.json';app.execute('author_experiment',dict(path=path,scene=scene,request_id=name));return path
def run(path,strains):return app.execute('run_softening_experiment',dict(path=path,strains=strains))
s=decode((ROOT/'examples/material_softening_coupon.json').read_bytes());path=put(s,'coupon');props=s['material_profiles'][0]['properties'];E,Y,H=[props[k] for k in ['youngs_modulus_pa','yield_stress_pa','hardening_modulus_pa']];q=s['damage']['initiation_plastic_strain'];G=s['damage']['fracture_energy_j_m2'];h=s['geometry']['band_length_m'];area=s['geometry']['area_m2'];s0=Y+H*q;e0=q+s0/E
validation=app.execute('validate_experiment',dict(path=path));ef=validation['terminal_strain'];near(ef,q+2*G/(h*s0),1e-15)
strains=[0,Y/E,e0,(e0+ef)/2,q,(e0+ef)/2,ef,q,ef];result=run(path,strains);rows=result['frames'];old_e=old_s=work=maximum=0
for i,(e,v) in enumerate(zip(strains,rows)):
 maximum=max(maximum,e);plastic=min(q,max(0,(E*maximum-Y)/(E+H)))
 if maximum<=Y/E:capacity=E*maximum
 elif maximum<=e0:capacity=E*(Y+H*maximum)/(E+H)
 else:capacity=s0*(ef-maximum)/(ef-e0)
 stiffness=E if maximum<=e0 else capacity/(maximum-q)
 stress=stiffness*(e-plastic);near(v['stress_pa'],stress,1e-4);near(v['plastic_strain'],plastic,1e-15);near(v['damage'],1-stiffness/E,1e-12);near(v['force_n'],area*stress,1e-7);near(v['band_extension_m'],h*e,1e-15)
 work+=(old_s+stress)/2*(e-old_e);old_e,old_s=e,stress
 near(v['work_j_m3'],work,1e-5);near(v['work_j_m3'],v['elastic_energy_j_m3']+v['hardening_energy_j_m3']+v['plastic_dissipation_j_m3']+v['damage_dissipation_j_m3'],1e-8)
 if i:check(v['damage']>=rows[i-1]['damage'] and v['damage_dissipation_j_m3']>=rows[i-1]['damage_dissipation_j_m3'])
near(rows[-1]['damage_dissipation_j_m2'],G,1e-6);check(rows[-1]['damage']==1 and rows[-1]['stress_pa']==0);check(rows[4]['damage']==rows[3]['damage']);near(rows[5]['stress_pa'],rows[3]['stress_pa'])
# Canonical binary layout is independently decoded, with exact JSON values.
b=bytes.fromhex(result['final_checkpoint_hex']);check(len(b)==152 and b[:8]==b'CSSOF001');schema,law,step=struct.unpack_from('<IIQ',b,8);check((schema,law,step)==(1,1,len(strains)));v=struct.unpack_from('<16d',b,24);near(v[0],E);check(v[6]==rows[-1]['strain'] and v[9]==rows[-1]['damage'] and v[-1]==rows[-1]['work_j_m3'])
# Partitioning each linear branch preserves the endpoint response and exact work.
fine=[0]
for start,end in zip([0,Y/E,e0,(e0+ef)/2,q,(e0+ef)/2],[Y/E,e0,(e0+ef)/2,q,(e0+ef)/2,ef]):
 fine.extend(end if i==8 else start+(end-start)*i/8 for i in range(1,9))
fine_run=run(path,fine);near(fine_run['frames'][-1]['work_j_m3'],rows[6]['work_j_m3']);near(fine_run['frames'][-1]['damage_dissipation_j_m2'],G)
# Independent fixed-gauge series equilibrium with one active band. This is not a
# general FE localization proof: all other bands unload at frozen plastic q0.
mesh=[]
for n in [1,2,3]:
 scene=copy.deepcopy(s);length=.03/n;scene['geometry']['band_length_m']=length;p=put(scene,'band-'+str(n));terminal=app.execute('validate_experiment',dict(path=p))['terminal_strain'];values=[terminal if k==40 else e0+(terminal-e0)*k/40 for k in range(41)];r=run(p,values)
 for k,f in enumerate(r['frames']):
  fraction=k/40;expected_sigma=s0*(1-fraction);expected_u=.03*q+.03*s0/E+fraction*(2*G/s0-.03*s0/E);u=length*f['strain']+(.03-length)*(q+f['stress_pa']/E);near(f['stress_pa'],expected_sigma,1e-4);near(u,expected_u,1e-14);near(f['damage_dissipation_j_m2'],G*fraction,1e-6)
 mesh.append(dict(band_count=n,length_m=length,terminal_extension_m=u,energy_j_m2=r['frames'][-1]['damage_dissipation_j_m2']))
# Refusals are explicit, including unsupported schemas and late batch errors.
for strains in [[],[True],[None],[.011],[-.001],[ef+1e-9],[e0,0],[e0,ef,q-1e-9],[0]*65]:
 try:run(path,strains)
 except Refusal:check(True)
 else:raise AssertionError('Invalid strain history accepted')
for i in range(9):
 bad=copy.deepcopy(s)
 if i==0:bad['damage']['fracture_energy_j_m2']=0
 elif i==1:bad['geometry']['band_length_m']=.1
 elif i==2:bad['geometry']['band_length_m']=.0001
 elif i==3:bad['controls']['strain']=.001
 elif i==4:bad['damage']['source']=''
 elif i==5:bad['damage']['unexpected']=1
 elif i==6:bad['material_assignments'][0]['target']='beam'
 elif i==7:bad['geometry']['area_m2']=-1
 else:bad['schema']='unknown'
 raw=encode(bad);p='bad-'+str(i)+'.json';(a.output/p).write_bytes(raw)
 try:app.execute('run_softening_experiment',dict(path=p,strains=[0]))
 except Refusal:check(True)
 else:raise AssertionError('Invalid softening scene accepted')
check(run(path,strains=[0,e0])['frames'][-1]['damage']==0)
receipt=app.execute('author_experiment',dict(path=path,scene=s,request_id='coupon'));check(receipt['scene_sha256']==result['scene_sha256'])
bad=copy.deepcopy(s);bad['title']='Changed'
try:app.execute('author_experiment',dict(path=path,scene=bad,request_id='coupon'))
except Refusal as e:check(e.status=='conflict')
else:raise AssertionError('Conflicting author accepted')
# Actual stdio MCP and catalog/schema parity, not just direct Python dispatcher.
args=dict(path=path,strains=[0,e0,(e0+ef)/2,q]);expected=app.execute('run_softening_experiment',args);messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='softening',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/list',params={}),dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name='run_softening_experiment',arguments=args))]
p=subprocess.run([sys.executable,'-B',str(ROOT/'tools/structural_workbench.py'),'--workspace',str(a.output),'--native',str(a.binary),'mcp-stdio'],input=b''.join(encode(v) for v in messages),capture_output=True);check(p.returncode==0);responses=[decode(x) for x in p.stdout.splitlines()];tool=next(t for t in responses[-2]['result']['tools'] if t['name']=='run_softening_experiment');check(tool['inputSchema']['properties']['strains']['maxItems']==64);check(responses[-1]['result']['structuredContent']==expected)
(a.output/'history.json').write_bytes(encode(result));report=dict(status='passed',checks=checks,peak_stress_pa=s0,midpoint_stress_pa=rows[3]['stress_pa'],unloaded_stress_pa=rows[4]['stress_pa'],terminal_energy_j_m2=G,one_active_band_reference=mesh,scope='Independent backbone, work, unloading/reloading, canonical snapshot, one-band series coupon, strict refusal, immutable authoring and actual MCP');(a.output/'qualification.json').write_bytes(encode(report));print(json.dumps(report))
