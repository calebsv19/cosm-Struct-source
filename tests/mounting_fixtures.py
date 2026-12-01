"""Synthetic geometry and explicitly assumed inputs, never van capacity data."""
from copy import deepcopy


def basis(source='Synthetic reference input; not a measured van property'):
    return dict(status='assumed', source=source)


def cabinet(rigid=False):
    m = dict(schema='structural_sim_spatial_model_v1', profile='frame_3d',
             coordinate_system='right_handed_z_up_meters', length_unit='m', gravity_m_s2=[0,0,-9.80665],
             nodes=[dict(id='cabinet', xyz_m=[.30,0,.20])],
             materials=[dict(id='wood',youngs_modulus_pa=1e10,shear_modulus_pa=4e9,poisson_ratio=.25,density_kg_m3=500)],
             sections=[dict(id='rail',area_m2=.00152,iy_m4=2.026666666666667e-7,iz_m4=1.829066666666667e-7,
                            torsion_j_m4=3.16e-7,extreme_y_m=.019,extreme_z_m=.02)],
             members=[],panels=[],supports=[],loads=[],connections=[])
    parts = [dict(id='cabinet',role='cabinet',member_ids=[],node_ids=['cabinet'],basis=basis(),source_refs=[]),
             dict(id='inserts',role='fastener',member_ids=[],node_ids=[],basis=basis('Unspecified insert/bolt stack represented by one elastic interface per mounting location'),source_refs=[]),
             dict(id='rails',role='furring',member_ids=[],node_ids=[],basis=basis('Nominal isotropic rail stand-in; no wood strength/grade assigned'),source_refs=[]),
             dict(id='body',role='body_support',member_ids=[],node_ids=[],basis=basis('Local rib compliance stand-in; no gauge or capacity inferred'),source_refs=[])]
    interfaces=[]
    def joint(key,a,b,kind,offset_a,offset_b,mask,stiff,stack):
        m['connections'].append(dict(id=key,node_a=a,node_b=b,kind=kind,dof_mask=mask,axis_x=[1,0,0],
                                    local_y_hint=[0,1,0],offset_a_m=offset_a,offset_b_m=offset_b,stiffness=stiff))
        interfaces.append(dict(id=key,connection_id=key,stack=stack,behavior='exact_tie' if kind==0 else 'linear_elastic',
                               stiffness_basis=basis(),installation_ref='synthetic_reference',
                               installation_conditions='Unknown van gauge, hole/grip, edge distance, tool, preload and body joint details; not a qualified installation',capacity_checks=[]))
    for row,z in enumerate([0,.4]):
        keys=[]
        for col,y in enumerate([-.5,0,.5]):
            key='r%d%d'%(row,col); keys.append(key)
            m['nodes'].append(dict(id=key,xyz_m=[.04,y,z]));parts[2]['node_ids'].append(key)
            if col==1 or rigid:
                joint('tie_'+key,'cabinet',key,0,[-.26,y,z-.2],[0,0,0],63,[0]*6,['cabinet','rails'])
            if col!=1:
                g='g'+key;b='b'+key
                for k in (g,b):
                    m['nodes'].append(dict(id=k,xyz_m=[0,y,z]));parts[3]['node_ids'].append(k)
                m['supports'].append(dict(id='support_'+key,node=g,dof_mask=63))
                joint('body_'+key,g,b,1,[0]*3,[0]*3,7,[2e6,2e6,2e6,0,0,0],['body','inserts'])
                joint('mount_'+key,b,key,1,[0]*3,[-.04,0,0],7,[1e6,1e6,1e6,0,0,0],['body','inserts','rails'])
        for i in range(2):
            k='rail_%d%d'%(row,i)
            m['members'].append(dict(id=k,node_a=keys[i],node_b=keys[i+1],material='wood',section='rail',
                                     local_y_hint=[1,0,0],release_a=0,release_b=0,deflection_limit_m=.005))
            parts[2]['member_ids'].append(k)
    return dict(schema='structural_sim_mounting_assembly_v1',id='eccentric_cabinet_reference',
                coordinate_system='right_handed_z_up_meters',
                reference=dict(id='synthetic_mounting_bay',revision='1',frame='Local +X inward, +Y along rails, +Z up',
                               geometry_basis='Synthetic bay inspired by a cabinet load path; not registered to actual101 or fabrication geometry'),
                load_case=dict(id='self_weight',description='20 kg authored cabinet/payload plus rail density gravity; no vehicle service acceleration rating',basis=basis()),
                parts=parts,interfaces=interfaces,
                payloads=[dict(id='cabinet_contents',part_id='cabinet',node='cabinet',mass_kg=20,com_offset_m=[0,0,0],basis=basis('Combined cabinet/contents placeholder; separate actual masses are not yet available'))],
                model=m)


def transform(d, rotation, translation):
    """Rigid change of geometry and physical load orientation for covariance proof."""
    d=deepcopy(d)
    def rot(v):return [sum(rotation[i][j]*v[j] for j in range(3)) for i in range(3)]
    for n in d['model']['nodes']:n['xyz_m']=[x+t for x,t in zip(rot(n['xyz_m']),translation)]
    d['model']['gravity_m_s2']=rot(d['model']['gravity_m_s2'])
    for m in d['model']['members']:m['local_y_hint']=rot(m['local_y_hint'])
    for j in d['model']['connections']:
        for f in ['axis_x','local_y_hint','offset_a_m','offset_b_m']:j[f]=rot(j[f])
    for p in d['payloads']:p['com_offset_m']=rot(p['com_offset_m'])
    for l in d['model']['loads']:
        if l['local']==0:l['values']=rot(l['values'][:3])+rot(l['values'][3:])
    return d
