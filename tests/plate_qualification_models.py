"""Frozen qualification authors; no native/reference execution at import."""
import json
from pathlib import Path

def plate(nx=16,ny=16,length=1,height=1,thickness=.01,support='hard_ss',orthotropic=None,angle=0,patch=None):
 m=json.loads((Path(__file__).resolve().parents[1]/'examples/plate_2d.json').read_text())
 m['gravity_m_s2']=[0,0,0]
 m['loads'][0]['pressure_pa']=-100*(thickness/.03)**3/max(length,height)**4
 for n,(x,y) in zip(m['nodes'],[(0,0),(length,0),(length,height),(0,height)]):n.update(x_m=x,y_m=y)
 m['panels'][0].update(divisions_x=nx,divisions_y=ny,thickness_m=thickness,material_angle_rad=angle,displacement_limit_m=1)
 for i,r in enumerate(m['region_supports']):
  r['dof_mask']=56 if support=='clamped' else (8|(32 if i%2==0 else 16)) if support=='hard_ss' else 8
 if support=='shelf':m['region_supports']=[m['region_supports'][1],m['region_supports'][3]]
 if support=='cantilever':m['region_supports']=[dict(id='root',region='edge3',dof_mask=56)]
 if orthotropic:m['materials'][0]['orthotropic']=orthotropic
 if patch:m['loads'][0]['patch']=patch
 return m

def orthotropic():
 return dict(ex_pa=12e9,ey_pa=4e9,gxy_pa=1e9,nu_xy=.25,gxz_pa=.8e9,gyz_pa=.5e9,allowable_y_tension_pa=8e6,allowable_y_compression_pa=6e6)
