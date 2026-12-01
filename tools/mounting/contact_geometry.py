"""Work-conjugate offset mapping and input load authoring, not a contact law."""
from copy import deepcopy
import math
from .document import cross
from ss4.contracts import require


def axes(j):
    x=j['axis_x'];length=math.hypot(*x);require(length>0,'Zero contact axis','invalid_model');x=[v/length for v in x]
    y=j['local_y_hint'];dot=sum(a*b for a,b in zip(x,y));y=[b-dot*a for a,b in zip(x,y)]
    length=math.hypot(*y);require(length>1e-12,'Degenerate contact basis','invalid_model');y=[v/length for v in y]
    return [x,y,cross(x,y)]


def relative(j, raw):
    nodes={n['id']:n['displacement'] for n in raw['nodes']};ends=[]
    for name,offset in [('node_a','offset_a_m'),('node_b','offset_b_m')]:
        u=nodes[j[name]];arm=cross(u[3:],j[offset]);ends.append([u[i]+arm[i] for i in range(3)])
    delta=[ends[1][i]-ends[0][i] for i in range(3)]
    return [sum(a*b for a,b in zip(axis,delta)) for axis in axes(j)]


def add_pair(model,j,force_on_a,key):
    basis=axes(j);world=[sum(basis[k][i]*force_on_a[k] for k in range(3)) for i in range(3)]
    for label,sign in [('a',1),('b',-1)]:
        f=[sign*x for x in world]
        model['loads'].append(dict(id=key+'_'+label,target=j['node_'+label],kind=0,local=0,
                                  values=f+cross(j['offset_'+label+'_m'],f)))
    require(len(model['loads'])<=128,'Contact equivalent-load capacity exceeded','capacity')


def scaled(model, factor):
    m=deepcopy(model);m['gravity_m_s2']=[factor*v for v in m['gravity_m_s2']]
    for load in m['loads']:load['values']=[factor*v for v in load['values']]
    return m


def preload(model,groups,joints,factor):
    for g in groups:
        j=joints[g['interface_id']]
        for i,p in enumerate(g['bypasses']):
            force=-p['stiffness_n_per_m'][0]*p.get('normal_rest_shift_m',0)*factor
            if force:add_pair(model,j,[force,0,0],'pre_'+g['id']+'_'+str(i))
