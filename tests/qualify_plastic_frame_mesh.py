"""Selected portal mesh study against independently integrated finer meshes."""
import argparse,copy,json,sys
from pathlib import Path
from plastic_frame_reference import reference
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from ss4.dispatch import Workbench
from ss4.contracts import encode,decode
p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);app=Workbench(a.output,a.binary);base=decode((ROOT/'examples/plastic_frame_portal.json').read_bytes())
def mesh(segments):
 s=copy.deepcopy(base);s['nodes']=[n for n in s['nodes'] if not n['id'].startswith(('mid','lower'))];s['members']=[m for m in s['members'] if m['id'].startswith('roof')];s['material_assignments']=[v for v in s['material_assignments'] if v['target'].startswith('roof')]
 for side,profile in [('left','left-weak'),('right','right-strong')]:
  chain=['base-'+side]
  for j in range(1,segments):
   id=f'{side}-{j}';s['nodes'].append(dict(id=id,x_m=0 if side=='left' else 2,y_m=([.4,1.0][j-1] if segments==3 else 2*j/segments),fixed=[False]*3));chain.append(id)
  chain.append('top-'+side)
  for j in range(segments):
   id=f'{side}-member-{j}';s['members'].append(dict(id=id,node_a=chain[j],node_b=chain[j+1],width_m=.05,height_m=.1));s['material_assignments'].append(dict(target=id,profile=profile))
 return s
factors=[0,.1,.4,.6,.7,.8,1,.8,.4,0];values={}
for n in [2,3,6,12]:
 s=mesh(n);reference_frames=reference(s,factors);at=3*next(i for i,v in enumerate(s['nodes']) if v['id']=='top-mid');values[n]=dict(loaded=float(reference_frames[6]['u'][at]),residual=float(reference_frames[-1]['u'][at]),right_share=float(-reference_frames[6]['reaction'][3]/25000))
 if n<=3:
  path=f'mesh-{n}.json';(a.output/path).write_bytes(encode(s));frames=app.execute('run_plastic_frame_experiment',dict(path=path,factors=factors))['frames'];assert abs(frames[6]['displacement'][at]-values[n]['loaded'])<1e-7;assert abs(frames[-1]['displacement'][at]-values[n]['residual'])<1e-7
fine=values[12];errors={n:{k:abs(v[k]-fine[k])/abs(fine[k]) for k in fine} for n,v in values.items() if n!=12};assert errors[3]['loaded']<errors[2]['loaded'];assert errors[3]['residual']<errors[2]['residual'];print(json.dumps(dict(values=values,errors=errors)));assert errors[3]['loaded']<.05 and errors[3]['residual']<.15
report=dict(status='passed',values=values,relative_errors_vs_12_column_segments=errors,scope='Selected fixed fiber quadrature portal only; mesh sensitivity, no continuum plastic hinge claim');(a.output/'qualification.json').write_bytes(encode(report));print(json.dumps(report))
