"""Bind explicit body inertia through native exact rigid kinematics."""
from copy import deepcopy
from drawer.author import compile_assembly
from mounting.document import compile_model
from .document import validate


def compile_dynamic(d,c):
    validate(d);assembly=compile_assembly(d['static_study'],c);model=compile_model(assembly)
    datum=next(n['xyz_m'] for n in model['nodes'] if n['id']=='drawer')
    props={v['id']:v for v in d['inertia']};masses=[]
    for i,p in enumerate([d['static_study']['drawer'],*d['static_study']['contents']]):
        key='inertia_'+str(i);offset=p['com_m']
        model['nodes'].append(dict(id=key,xyz_m=[datum[j]+offset[j] for j in range(3)]))
        model['connections'].append(dict(id='inertia_tie_'+str(i),node_a='drawer',node_b=key,kind=0,dof_mask=63,
            axis_x=[1,0,0],local_y_hint=[0,1,0],offset_a_m=list(offset),offset_b_m=[0]*3,stiffness=[0]*6))
        masses.append(dict(node=key,mass_kg=p['mass_kg'],offset_m=[0]*3,inertia_kg_m2=list(props[p['id']]['inertia_kg_m2'])))
    return assembly,model,masses


def support_motions(d,model):
    return [dict(support_id=s['id'],component=d['excitation']['component'],history=deepcopy(d['excitation']['history'])) for s in model['supports']]


def baseline_arguments(d,path,masses):
    return dict(path=str(path),spatial=True,masses=masses,mode_count=6,
        damping=dict(alpha_m=d['damping']['alpha_m_per_s'],beta_k=d['damping']['beta_k_s']),initial=dict(kind='preload'))
