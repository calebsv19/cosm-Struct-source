"""Frozen SS2 qualification model authors; no solver/test execution at import."""
import copy,json,math
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def example(name):return json.loads((ROOT/'examples'/('membrane_'+name+'.json')).read_text())
def tension(nx=4,ny=2):
 m=example('tension');m['panels'][0].update(divisions_x=nx,divisions_y=ny);return m
def bending(length,nx,ny):
 m=json.loads((ROOT/'tests/ss2_qualification_inputs/pure_bending_nu_zero.json').read_text());m['panels'][0].update(divisions_x=nx,divisions_y=ny)
 for n in m['nodes']:n['x_m']*=length/2
 return m
def racking(nx,ny):
 m=tension(nx,ny);m['supports']=[];m['region_supports']=[dict(id='bottom_fixed',region='bottom',dof_mask=3)];m['regions']=[dict(id='bottom',panel='panel',edge=0,start=0,end=1),dict(id='top',panel='panel',edge=2,start=0,end=1)];m['loads']=[dict(id='rack',target='top',kind='edge_line',components=[20000,0,0,0,0,0],pressure_pa=0)];return m
def combined(angle=0,ratio=1):
 m=example('shear');m['panels'][0].update(divisions_x=4,divisions_y=2,material_angle_rad=angle)
 ex=10e9*ratio;ey=10e9;nu=.02 if ratio<1 else .2
 m['materials'][0]['orthotropic']=dict(ex_pa=ex,ey_pa=ey,gxy_pa=2e9,nu_xy=nu,allowable_y_tension_pa=10e6,allowable_y_compression_pa=10e6)
 for load,xy in zip(m['loads'],[[-.3e6,.5e6],[1e6,.3e6],[.3e6,-.5e6],[-1e6,-.3e6]]):load['components']=xy+[0,0,0,0]
 return m
def discrete_cases():
 cases=[]
 for nu in [-.5,0,.25,.49]:
  m=tension();m['materials'][0]['poisson_ratio']=nu;cases.append(('tension_nu_'+str(nu),m))
 m=example('shear');cases.append(('shear',m))
 m=tension();m['loads'][0]['components'][0]=-1e6;cases.append(('compression',m))
 m=tension();m['panels'][0]['thickness_m']=.04;cases.append(('thickness',m))
 for aspect in [1,10,100]:
  m=tension(4,2)
  for n in m['nodes']:n['x_m']*=aspect/2
  cases.append(('aspect_'+str(aspect),m))
 m=tension();m['nodes'][2]['x_m']=2.3;m['nodes'][3]['x_m']=.2;m['region_supports'][0]['dof_mask']=3;m['supports']=[];cases.append(('skew_clamped',m))
 m=tension();m['gravity_m_s2']=[3,-10,0];m['region_supports'][0]['dof_mask']=3;m['supports']=[];cases.append(('gravity_and_traction',m))
 m=tension();m['region_supports'][0]['dof_mask']=3;m['supports']=[];angle=.37;c,s=math.cos(angle),math.sin(angle)
 for n in m['nodes']:x,y=n['x_m'],n['y_m'];n.update(x_m=c*x-s*y,y_m=s*x+c*y)
 m['loads'][0]['edge_basis']=True;cases.append(('rotated_clamp',m))
 for stiffness in [1e5,1e8,1e11]:
  m=example('two_panel');m['attachments'][0]['stiffness']=[stiffness,stiffness,0];cases.append(('finite_interface_'+str(stiffness),m))
 m=example('two_panel');m['attachments'][0].update(kind='rigid',stiffness=[0,0,0]);cases.append(('exact_interface',m))
 m=example('two_panel');m['attachments'][0]['per_length']=True
 for n in m['nodes']:n['y_m']*=2
 cases.append(('per_length_interface',m));cases.append(('racking_discrete',racking(8,4)))
 return cases
