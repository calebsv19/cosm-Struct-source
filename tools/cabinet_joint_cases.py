#!/usr/bin/env python3
"""Author synthetic shelf/racking references for the existing mounting runner."""
import argparse
from pathlib import Path
from ss4.contracts import encode
from mounting.document import validate


def assumed(source='Synthetic stiffness/geometry assumption, not a product rating'):
    return dict(status='assumed', source=source)


def reference(kind='screw', configuration='shelf', divisions=8):
    if kind not in ('bearing_cleat','screw','bonded','grooved','integrated','screw_and_bond'):
        raise ValueError('Unknown joint type')
    if configuration not in ('shelf','racking') or type(divisions) is not int or not 2 <= divisions <= 16 or divisions % 2:
        raise ValueError('Reference needs shelf/racking and even divisions 2..16')
    if configuration=='racking' and kind=='bearing_cleat':
        raise ValueError('Bearing-only paths do not describe lateral cabinet joints')
    m=dict(schema='structural_sim_spatial_model_v1',profile='frame_3d',coordinate_system='right_handed_z_up_meters',
           length_unit='m',gravity_m_s2=[0,0,-9.80665] if configuration=='shelf' else [0,0,0],
           nodes=[],materials=[dict(id='effective_board',youngs_modulus_pa=8e9,shear_modulus_pa=3.2e9,
                                   poisson_ratio=.25,density_kg_m3=550)],
           sections=[dict(id='board',area_m2=.3*.018,iy_m4=.3*.018**3/12,iz_m4=.018*.3**3/12,
                          # Authored thin rectangle St Venant estimate; bending references do not load torsion.
                          torsion_j_m4=.3*.018**3/3*(1-.63*.018/.3),extreme_y_m=.15,extreme_z_m=.009)],
           members=[],panels=[],supports=[],connections=[],loads=[])
    d=dict(schema='structural_sim_mounting_assembly_v1',id=configuration+'_'+kind,
           coordinate_system=m['coordinate_system'],
           reference=dict(id='synthetic_cabinet_joint_bay',revision='1',frame='X span, Y board width, Z up',
                          geometry_basis='Synthetic single-board beam strips/frame, not actual101 fabrication geometry'),
           load_case=dict(id='shelf_gravity' if configuration=='shelf' else 'racking',
                          description='Uniform shelf load and board self-weight' if configuration=='shelf' else '100 N horizontal top load; density retained but gravity disabled',basis=assumed()),
           parts=[dict(id='boards',role='cabinet',member_ids=[],node_ids=[],basis=assumed(),source_refs=[]),
                  dict(id='support',role='body_support',member_ids=[],node_ids=[],basis=assumed('Fixed test-fixture support, not vehicle wall compliance'),source_refs=[])],
           interfaces=[],payloads=[],model=m,
           cabinet_model=dict(description='Effective single-board shelf and cabinet joint reference',boards=[],joints=[],response_nodes=[],response_displacement_limit_m=.005))
    if configuration=='racking':
        d['parts'].append(dict(id='columns',role='cabinet',member_ids=[],node_ids=[],basis=assumed(),source_refs=[]))
    def node(key,x,z,ground=False,owner=None):
        m['nodes'].append(dict(id=key,xyz_m=[x,0,z]));d['parts'][int(ground) if owner is None else owner]['node_ids'].append(key)
        m['supports'].append(dict(id='support_'+key,node=key,dof_mask=63 if ground else 42))
    def member(key,a,b,owner=0):
        m['members'].append(dict(id=key,node_a=a,node_b=b,material='effective_board',section='board',
                                 local_y_hint=[0,1,0],release_a=0,release_b=0,deflection_limit_m=.005))
        d['parts'][owner]['member_ids'].append(key)
    def joint(key,a,b):
        kinds=['screw','bonded'] if kind=='screw_and_bond' else [kind]
        paths=[];ids=[]
        for pk in kinds:
            iid=key+'_'+pk;ids.append(iid)
            kn,kt,kr={'bearing_cleat':(2e6,0,0),'screw':(2e6,2e6,0),
                      'bonded':(6e6,6e6,4000),'grooved':(4e6,4e6,2000),
                      'integrated':(1e8,1e8,1e6)}[pk]
            stiff=[kn,0,kt,0,kr,0]
            m['connections'].append(dict(id=iid,node_a=a,node_b=b,kind=1,
                                         dof_mask=sum(1<<i for i,k in enumerate(stiff) if k>0),
                                         axis_x=[0,0,1],local_y_hint=[0,1,0],offset_a_m=[0]*3,offset_b_m=[0]*3,stiffness=stiff))
            d['interfaces'].append(dict(id=iid,connection_id=iid,stack=['support','boards'] if configuration=='shelf' else ['columns','boards'],
                                        behavior='linear_elastic',stiffness_basis=assumed(),installation_ref='synthetic_joint',
                                        installation_conditions='No product/adhesive/fastener/gauge/installation qualification',capacity_checks=[]))
            paths.append(dict(id=iid,kind=pk,fastener_count=2 if pk=='screw' else 0,evidence=assumed()))
        d['cabinet_model']['joints'].append(dict(id=key,interface_ids=ids,paths=paths,engagement_m=.012,
                                                edge_distance_m=.025,substrate_thickness_m=.018,geometry_basis=assumed(),
                                                bond_evidence=assumed('No adhesive preparation, cure, bond-line or durability evidence supplied')))
    if configuration=='shelf':
        for i in range(divisions+1):node('s'+str(i),.8*i/divisions,0)
        for i in range(divisions):member('shelf'+str(i),'s'+str(i),'s'+str(i+1))
        for side,i in [('left',0),('right',divisions)]:
            node(side,.8*i/divisions,0,True);joint(side,side,'s'+str(i))
        # Remove the irrelevant in-plane rigid translation for bearing-only references.
        m['supports'].append(dict(id='axial_anchor',node='s'+str(divisions//2),dof_mask=1))
        for row in m['members']:
            m['loads'].append(dict(id='contents_'+row['id'],target=row['id'],kind=1,local=0,values=[0,0,-300,0,0,0]))
        d['cabinet_model']['response_nodes']=['s'+str(divisions//2)]
    else:
        for side,x in [('l',0),('r',.8)]:
            for i in range(3):node(side+str(i),x,.4*i, i==0,owner=2)
            for i in range(2):member(side+'col'+str(i),side+str(i),side+str(i+1),owner=2)
        for row,z in [(1,.4),(2,.8)]:
            for i in range(divisions+1):node('b%d_%d'%(row,i),.8*i/divisions,z)
            for i in range(divisions):member('rail%d_%d'%(row,i),'b%d_%d'%(row,i),'b%d_%d'%(row,i+1))
            for side,i in [('l',0),('r',divisions)]:joint('join'+side+str(row),side+str(row),'b%d_%d'%(row,i))
        m['loads'].append(dict(id='rack_force',target='l2',kind=0,local=0,values=[100,0,0,0,0,0]))
        d['cabinet_model']['response_nodes']=['l2','r2']
    d['cabinet_model']['boards']=[dict(id='board_'+part['id'],part_id=part['id'],member_ids=list(part['member_ids']),
                                          product='Synthetic effective directional board, not specified plywood/wood grade',
                                          grain_or_product_axis='along_member',width_m=.3,thickness_m=.018,
                                          stiffness_basis=assumed('Effective E=8 GPa along each member; no orthotropic plate claim'),composite_action='none') for part in d['parts'] if part['member_ids']]
    validate(d)
    return d


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('configuration',choices=('shelf','racking'))
    p.add_argument('--joint',choices=('bearing_cleat','screw','bonded','grooved','integrated','screw_and_bond'),default='screw')
    p.add_argument('--divisions',type=int,default=8);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();d=reference(a.joint,a.configuration,a.divisions)
    with a.output.open('xb') as f:f.write(encode(d))
    print(a.output)


if __name__=='__main__':main()
