"""Independent quadrature/SVD/energy-AD references for new native modal probe."""
import argparse,json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from confidence.frame import model
from confidence.runner import mode_run,mode_identity
from loaded_braced_assembly import excitation,read_record
from loaded_assembly_reference import solve
from frame_connections_reference import native_expansion
from braced_frame_assembly import encoded
p=argparse.ArgumentParser();p.add_argument('--native',type=Path,required=True);p.add_argument('--workspace',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);binding=mode_identity(a.native);checks=0;metrics={}
def check(v,label):
 global checks
 checks+=1
 assert v,label
def relative(x,y):return np.linalg.norm(np.asarray(x)-y)/max(np.linalg.norm(y),1e-20)
for mesh in (1,2,4,5,6):
 scene,masses=model(mesh);r=mode_run(a.native,scene,dict(excitation=excitation(scene,50),masses=masses));old=read_record(a.workspace,'modes-m'+str(mesh))['result']
 if mesh==6:check(r['status']=='refused' and r['diagnostic']==old['diagnostic'],'Capacity refused in both builds');continue
 check(r['status']=='completed','Successful ordinary native mode case');reference=solve(scene,masses);T=native_expansion(r,scene);n=r['free_coordinates'];K=np.array(r['stiffness']).reshape(n,n);M=np.array(r['mass']).reshape(n,n);vectors=np.array([mode['vector'] for mode in r['modes']]).T
 check(relative(K,T.T@reference['K']@T)<1e-10,'Independent loaded tangent');check(relative(M,T.T@reference['M']@T)<1e-11,'Independent reference mass');check(np.linalg.norm(vectors.T@M@vectors-np.eye(16))<1e-8,'Native modal mass orthonormality')
 check(relative(K,np.array(old['stiffness']).reshape(n,n))<1e-12,'Strict/sanitizer tangent parity');check(relative(M,np.array(old['mass']).reshape(n,n))<1e-12,'Strict/sanitizer mass parity')
 frequencies=np.array([mode['frequency_hz'] for mode in r['modes']]);error=max(abs(frequencies/reference['frequencies'][:16]-1));check(error<1e-8,'Independent full-spectrum frequencies');check(max(abs(frequencies/np.array([m['frequency_hz'] for m in old['modes']])-1))<1e-10,'Strict/sanitizer probe agreement')
 for i,mode in enumerate(r['modes']):
  residual=K@vectors[:,i]-mode['eigenvalue']*M@vectors[:,i];scale=(np.linalg.norm(K)+mode['eigenvalue']*np.linalg.norm(M))*np.linalg.norm(vectors[:,i]);check(np.linalg.norm(residual)/scale<1e-10,'Independent eigen-equation backward error under unchanged native contract')
 actions=[float(np.linalg.norm(K@vectors[:,i]-mode['eigenvalue']*M@vectors[:,i])/max(np.linalg.norm(K@vectors[:,i]),1)) for i,mode in enumerate(r['modes'])]
 metrics[str(mesh)]=dict(maximum_frequency_relative_error=float(error),mass_orthogonality_norm=float(np.linalg.norm(vectors.T@M@vectors-np.eye(16))),modal_action_scaled_residuals=actions)
# Actual request admission checks; no unexpected key/changed mass silently ignored.
scene,masses=model(1)
for request in [dict(excitation=excitation(scene,50),masses=masses,unexpected=1),dict(excitation=[0.],masses=masses)]:check(mode_run(a.native,scene,request)['status']=='refused','Invalid request refused')
(a.output/'result.json').write_bytes(encoded(dict(passed=True,checks=checks,metrics=metrics,native=binding)));print('Passed',checks)
