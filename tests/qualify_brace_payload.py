"""Independent linear brace-attachment/payload matrix on the retained assembly."""
import argparse,json,sys
from pathlib import Path
import numpy as np
from frame_connections_reference import assemble,native_expansion
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from loaded_braced_assembly import model
from braced_frame_assembly import encoded,static_summary
from ss4.native import NativeSession

p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);checks=0;rows={}
def check(value,label):
 global checks
 checks+=1
 assert value,label
def close(x,y,label):
 x,y=np.asarray(x),np.asarray(y);check(np.linalg.norm(x-y)<=1e-9+1e-6*np.linalg.norm(y),label)
with NativeSession(a.binary,a.output) as session:
 for attachment in ('rigid','pinned','semi','soft'):
  for payload in (0.,200.):
   scene,masses=model(attachment,payload,'lateral');path=a.output/'model.json';path.write_bytes(encoded(scene));native=session.solve(path);ref=assemble(scene)
   nodes={n['id']:n for n in native['nodes']};u=np.array([[nodes[n['id']][k] for k in ('ux_m','uy_m','rz_rad')] for n in scene['nodes']]).ravel();close(u,ref['u'],'Independent lateral compliance')
   base=session.call('dynamic_baseline',dict(path='model.json',masses=masses,mode_count=16));Q=native_expansion(base,scene);n=base['free_coordinates'];M=ref['mass'].copy();indices={node['id']:i for i,node in enumerate(scene['nodes'])}
   for mass in masses:
    i=3*indices[mass['node']];M[i,i]+=mass['mass_kg'];M[i+1,i+1]+=mass['mass_kg']
   close(np.array(base['mass']).reshape(n,n),Q.T@M@Q,'Independent physical payload mass')
   close(np.array(base['stiffness']).reshape(n,n),Q.T@ref['k']@Q,'Independent brace spring stiffness')
   Z=ref['nullspace'];mr=Z.T@M@Z;kr=Z.T@ref['k']@Z;inv=np.linalg.solve(np.linalg.cholesky(mr).T,np.eye(len(mr)));frequencies=np.sqrt(np.linalg.eigvalsh(inv.T@kr@inv))/(2*np.pi)
   close([m['frequency_hz'] for m in base['modes']],frequencies[:16],'Independent brace/payload frequencies')
   for cut in static_summary(scene,native)['cuts']:
    for key in ('imbalance_n','vertical_imbalance_n','moment_imbalance_nm'):check(abs(cut[key])<1e-6,'Story-cut balance')
   rows[f'{attachment}-{payload}']=dict(mass=base['mass_kg'],first_frequency=base['modes'][0]['frequency_hz'])
  close(rows[f'{attachment}-200.0']['mass']-rows[f'{attachment}-0.0']['mass'],200,'Payload mass added exactly once')
  check(rows[f'{attachment}-200.0']['first_frequency']<rows[f'{attachment}-0.0']['first_frequency'],'Added mass lowers selected frequency')
(a.output/'result.json').write_bytes(encoded(dict(passed=True,checks=checks,cases=rows)));print('Passed',checks)
