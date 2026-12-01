"""Frozen SS3 continuum/reference refinement budgets; optional NumPy-only tool."""
import argparse,json,subprocess,tempfile,hashlib,math,time
from pathlib import Path
import numpy as np
from plate_qualification_models import plate,orthotropic
from plate_ritz_reference import reference,coefficients

def navier(m,order,points):
 p=m['panels'][0];a=m['nodes'][1]['x_m'];b=m['nodes'][3]['y_m'];D,S=coefficients(m['materials'][0],p['thickness_m'],p.get('material_angle_rad',0));q=m['loads'][0]['pressure_pa'];points=np.asarray(points);w=np.zeros(len(points));mom=np.zeros((len(points),3));energy=0
 for i in range(1,order,2):
  for j in range(1,order,2):
   x=i*math.pi/a;y=j*math.pi/b;B=np.array([[0,0,x],[0,-y,0],[0,x,-y]]);T=np.array([[x,0,1],[y,-1,0]]);K=B.T@D@B+T.T@S@T;load=16*q/(math.pi**2*i*j);v=np.linalg.solve(K,np.array([load,0,0]));ss=np.sin(x*points[:,0])*np.sin(y*points[:,1]);cc=np.cos(x*points[:,0])*np.cos(y*points[:,1]);cur=B@v;curves=np.column_stack([cur[0]*ss,cur[1]*ss,cur[2]*cc]);w+=v[0]*ss;mom+=curves@D.T;energy+=a*b/8*load*v[0]
 return dict(w=w,moment=mom,energy=energy)

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--binary',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);args=ap.parse_args();rows=[];checks=0;inputs=[]
 with tempfile.TemporaryDirectory(prefix='ss3-continuum-') as folder:
  def native(m):
   path=Path(folder)/'model.json';path.write_text(json.dumps(m));inputs.append(m);saved=args.output.parent/'continuum_inputs'/f'{len(inputs):03d}.json';saved.parent.mkdir(exist_ok=True);saved.write_text(json.dumps(m,indent=2)+'\n');p=subprocess.run([str(args.binary),'--input-root',folder,'solve-static',str(path)],capture_output=True,text=True,timeout=120)
   assert p.returncode==0,p.stderr;return json.loads(p.stdout)
  # Hard supports explicitly constrain edge-normal rotations; soft w-only supports are separate Ritz cases.
  for ratio in [1,2,4]:
   for t in [.001,.005,.01,.05,.1]:
    m=plate(32,32,length=ratio,thickness=t,support='hard_ss');r=native(m);points=[[ratio/2,.5]];ref=navier(m,80,points);fine=navier(m,120,points);center=next(n['w_m'] for n,xy in zip(r['nodes'],r['mesh']['nodes']) if abs(xy['x_m']-ratio/2)<1e-12 and abs(xy['y_m']-.5)<1e-12)
    error=abs(center/fine['w'][0]-1);en=abs(r['strain_energy_j']/fine['energy']-1);conv=max(abs(ref['w'][0]/fine['w'][0]-1),abs(ref['energy']/fine['energy']-1))
    assert conv<.0005 and error<.02 and en<.02,(ratio,t,error,en,conv);checks+=3
    rows.append(dict(kind='navier',aspect=ratio,thickness=t,mesh=[32,32],sag_error=error,energy_error=en,reference_order_convergence=conv));print('Navier',ratio,t,error,en,flush=True)
  refinement=[]
  for ratio in [1,2,4]:
   errors=[]
   for n in [4,8,16,32]:
    m=plate(n,n,length=ratio,thickness=.01);r=native(m);samples=[p for c in r['cells'] for p in c['points'] if .3*ratio<p['x_m']<.7*ratio and .3<p['y_m']<.7];pts=[[p['x_m'],p['y_m']] for p in samples];pts.insert(0,[ratio/2,.5]);ref=navier(m,120,pts);center=r['nodes'][(n//2)*(n+1)+n//2]['w_m'];error=abs(center/ref['w'][0]-1);field=np.linalg.norm(np.array([p['moment_nm_per_m'] for p in samples])-ref['moment'][1:])/np.linalg.norm(ref['moment'][1:]);errors.append(error)
    rows.append(dict(kind='navier_refinement',aspect=ratio,mesh=[n,n],sag_error=error,interior_moment_rms_error=field));print('refinement',ratio,n,error,field,flush=True)
   assert errors[-1]<errors[0] and errors[-1]<.02 and field<.05;checks+=3
  studies=[('clamped',.01,None,0,None),('clamped',.03,None,0,None),('clamped',.1,None,0,None),('shelf',.01,None,0,None),('shelf',.03,None,0,None),('shelf',.1,None,0,None),('soft_ss',.05,None,0,None),('clamped',.03,orthotropic(),math.pi/6,None),('shelf',.03,orthotropic(),-math.pi/4,[.2,.25,.7,.8])]
  for kind,t,o,angle,patch in studies:
   m=plate(32,32,thickness=t,support=kind,orthotropic=o,angle=angle,patch=patch);r=native(m)
   # Compare raw native Gauss moments inside central region, away from singular boundaries/patch edges.
   samples=[p for c in r['cells'] for p in c['points'] if .35<p['x_m']<.65 and .35<p['y_m']<.65]
   points=np.array([[p['x_m'],p['y_m']] for p in samples]);target=np.array([p['moment_nm_per_m'] for p in samples]);points=np.vstack([[.5,.5],points])
   a=reference(m,kind,20);b=reference(m,kind,24);aw,am,_=a['evaluate'](points);bw,bm,_=b['evaluate'](points)
   globalconv=max(abs(a['energy']/b['energy']-1),abs(aw[0]/bw[0]-1));fieldconv=np.linalg.norm(am[1:]-bm[1:])/np.linalg.norm(bm[1:]);center=r['nodes'][16*33+16]['w_m'];error=abs(center/bw[0]-1);en=abs(r['strain_energy_j']/b['energy']-1);field=np.linalg.norm(target-bm[1:])/np.linalg.norm(bm[1:])
   assert globalconv<.0025 and fieldconv<.005,(kind,globalconv,fieldconv)
   assert error<.02 and en<.02 and field<.05,(kind,error,en,field);checks+=5
   rows.append(dict(kind=kind,thickness=t,orthotropic=bool(o),angle=angle,patch=patch,mesh=[32,32],sag_error=error,energy_error=en,interior_moment_rms_error=field,reference_global_convergence=globalconv,reference_field_convergence=fieldconv,reference_coordinates=b['coordinates']))
   print('Ritz',rows[-1],flush=True)
  # Principal orthotropic and rotated-coordinate coverage includes continuum comparisons.
  for angle in [0,math.pi/2]:
   m=plate(32,32,thickness=.03,orthotropic=orthotropic(),angle=angle);r=native(m);ref=navier(m,120,[[.5,.5]]);error=abs(r['nodes'][16*33+16]['w_m']/ref['w'][0]-1);assert error<.02;checks+=1;rows.append(dict(kind='orthotropic_navier',angle=angle,sag_error=error))
 args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(dict(checks=checks,input_cases=len(inputs),budgets=dict(global_=0.02,interior=0.05,reference_global=.0025,reference_field=.005),cases=rows),indent=2)+'\n')
if __name__=='__main__':main()
