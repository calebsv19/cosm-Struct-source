"""Frozen external plate discrete parity checks, validation-only."""
import argparse,json,subprocess,tempfile,copy,math
from pathlib import Path
import numpy as np
from plate_qualification_models import plate
from plate_opensees_reference import solve

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--binary',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);args=ap.parse_args();rows=[];count=0
 with tempfile.TemporaryDirectory(prefix='ss3-opensees-') as folder:
  for kind in ['hard_ss','soft_ss','clamped','shelf','cantilever','joined_rigid','joined_elastic']:
   for thickness in [.005,.1]:
    m=plate(8,6,length=2,height=1,thickness=thickness,support=kind);m['loads'][0]['pressure_pa']=-100*(thickness/.1)**3;m['loads'][0]['patch']=[.17,.23,.79,.86] if kind in ['shelf','clamped'] else [0,0,1,1]
    if kind.startswith('joined'):
     m['nodes']=[dict(id=n,x_m=x,y_m=y) for n,x,y in [('a',0,0),('b',1,0),('c',1,1),('d',0,1),('e',1,0),('f',2,0),('g',2,1),('h',1,1)]]
     m['panels'][0].update(id='left',nodes=['a','b','c','d'],divisions_x=4);right=copy.deepcopy(m['panels'][0]);right.update(id='right',nodes=['e','f','g','h']);m['panels'].append(right)
     m['regions']=[dict(id='root',panel='left',edge=3,start=0,end=1),dict(id='a_join',panel='left',edge=1,start=0,end=1),dict(id='b_join',panel='right',edge=3,start=0,end=1)]
     m['region_supports']=[dict(id='root_support',region='root',dof_mask=56)]
     m['loads'][0]['target']='right';m['attachments']=[dict(id='join',region_a='a_join',region_b='b_join',kind='rigid' if kind=='joined_rigid' else 'elastic',dof_mask=56,stiffness=[0]*3 if kind=='joined_rigid' else [1e6,1e4,1e4])]
    path=Path(folder)/'model.json';path.write_text(json.dumps(m));saved=args.output.parent/'opensees_inputs'/f'{kind}_{thickness}.json';saved.parent.mkdir(exist_ok=True);saved.write_text(json.dumps(m,indent=2)+'\n');p=subprocess.run([str(args.binary),'--input-root',folder,'solve-static',str(path)],capture_output=True,text=True,check=True);r=json.loads(p.stdout);ref=solve(m)
    native=np.array([[n[k] for k in ['w_m','rx_rad','ry_rad']] for n in r['nodes']]);assert np.allclose(native,ref['u'],rtol=1e-6,atol=1e-10),(kind,thickness,np.max(np.abs(native-ref['u'])));count+=native.size
    react=[sum(v[k] for v in r['reactions']) for k in ['fz_n','mx_origin_nm','my_origin_nm']];assert np.allclose(react,ref['reactions'],rtol=1e-6,atol=1e-6);count+=3
    assert math.isclose(r['strain_energy_j'],ref['energy'],rel_tol=1e-6,abs_tol=1e-12);count+=1
    # OpenSees section moments use the opposite sign to native curvature-conjugate moments.
    native_fields=np.array([[p['moment_nm_per_m'] for p in c['points']] for c in r['cells']]);external=np.asarray(ref['fields'])[:,:,3:6]
    assert np.allclose(native_fields,-external,rtol=1e-6,atol=1e-6),(kind,thickness,native_fields[0],external[0]);count+=native_fields.size
    rows.append(dict(support=kind,thickness=thickness,mesh=[8,6],max_node_difference=float(np.max(np.abs(native-ref['u']))),energy=r['strain_energy_j']));print(kind,thickness,'pass',flush=True)
 args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(dict(reference='OpenSees3.8.0 ShellMITC4',cases=rows,comparisons=count),indent=2)+'\n')
if __name__=='__main__':main()
