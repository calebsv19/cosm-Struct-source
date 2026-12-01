"""Bounded spatial-frame fixtures, SI units, explicit local axes and J."""
import copy,math

def cantilever():
 return dict(schema='structural_sim_spatial_model_v1',profile='frame_3d',coordinate_system='right_handed_z_up_meters',length_unit='m',gravity_m_s2=[0,0,0],nodes=[dict(id='a',xyz_m=[0,0,0]),dict(id='b',xyz_m=[2,0,0])],materials=[dict(id='mat',youngs_modulus_pa=1e10,shear_modulus_pa=4e9,poisson_ratio=.25,density_kg_m3=600,allowable_tension_pa=1e7,allowable_compression_pa=1e7,allowable_shear_pa=1e6)],sections=[dict(id='sec',area_m2=.02,iy_m4=6.666e-5,iz_m4=1.666e-5,torsion_j_m4=4.58e-5,extreme_y_m=.05,extreme_z_m=.1,shear_area_y_m2=.02/1.5,shear_area_z_m2=.02/1.5,torsion_modulus_m3=.0005)],members=[dict(id='beam',node_a='a',node_b='b',material='mat',section='sec',local_y_hint=[0,1,0],release_a=0,release_b=0,deflection_limit_m=.01)],panels=[],supports=[dict(id='anchor',node='a',dof_mask=63)],loads=[dict(id='tip',target='b',kind=0,local=0,values=[100,-1000,-700,100,30,20])],connections=[])

def connector(kind=0,mask=63,offset=False):
 m=cantilever();m['nodes'].append(dict(id='c',xyz_m=[2,1,0] if offset else [2,0,0]));m['loads'][0]['target']='c';m['connections']=[dict(id='joint',node_a='b',node_b='c',kind=kind,dof_mask=mask,axis_x=[1,0,0],local_y_hint=[0,1,0],offset_a_m=[0,1,0] if offset else [0,0,0],offset_b_m=[0,0,0],stiffness=[1e6,2e6,3e6,4e4,5e4,6e4] if kind else [0]*6,force_limits=[1000 if mask&(1<<c) else 0 for c in range(6)])]
 return m

def portal():
 m=cantilever();m['nodes']=[dict(id=k,xyz_m=v) for k,v in zip('abcd',[[0,0,0],[.2,.3,2],[2,1,2.4],[2.4,1,0]])];m['members']=[dict(id='beam'+str(i),node_a=a,node_b=b,material='mat',section='sec',local_y_hint=[0,1,.1]) for i,(a,b) in enumerate(zip('abc','bcd'))];m['supports'].append(dict(id='right',node='d',dof_mask=63));m['loads'][0]['target']='c';m['gravity_m_s2']=[0,0,-9.81];return m

def rotate(vector,angle):
 axis=[x/math.sqrt(14) for x in [1,2,3]];c=math.cos(angle);s=math.sin(angle);dot=sum(x*y for x,y in zip(axis,vector));cross=[axis[1]*vector[2]-axis[2]*vector[1],axis[2]*vector[0]-axis[0]*vector[2],axis[0]*vector[1]-axis[1]*vector[0]]
 return [vector[i]*c+cross[i]*s+axis[i]*dot*(1-c) for i in range(3)]

def rotated(m,angle):
 m=copy.deepcopy(m)
 for n in m['nodes']:n['xyz_m']=rotate(n['xyz_m'],angle)
 for e in m['members']:e['local_y_hint']=rotate(e['local_y_hint'],angle)
 m['gravity_m_s2']=rotate(m['gravity_m_s2'],angle)
 for l in m['loads']:
  if not l['local']:l['values']=rotate(l['values'][:3],angle)+rotate(l['values'][3:],angle)
 for j in m['connections']:
  for k in ['axis_x','local_y_hint','offset_a_m','offset_b_m']:j[k]=rotate(j[k],angle)
 return m
