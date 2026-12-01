"""Compile fixed-configuration rigid drawer wrenches and compliant support paths."""
from copy import deepcopy
from .document import validate
from mounting.document import validate as validate_mounting


def compile_assembly(d, configuration):
    validate(d)
    from ss4.contracts import require
    require(configuration in d['configurations'],'Configuration is not part of the validated study','invalid_model')
    g=d['geometry'];cab=d['cabinet'];x=configuration['extension_m'];z=g['slide_height_m']
    def part(key,role):return dict(id=key,role=role,member_ids=[],node_ids=[],basis=cab['basis'] if key=='cabinet' else d['drawer']['basis'],source_refs=[])
    parts=[part('cabinet','cabinet'),part('drawer','cabinet'),part('fixture','body_support')]
    m=dict(schema='structural_sim_spatial_model_v1',profile='frame_3d',coordinate_system='right_handed_z_up_meters',length_unit='m',
           gravity_m_s2=list(d['acceleration_m_s2']),nodes=[dict(id='drawer',xyz_m=[x,0,z])],
           materials=[dict(id='rail_material',**deepcopy(cab['material']))],sections=[dict(id='rail_section',**deepcopy(cab['section']))],
           members=[],panels=[],supports=[],connections=[],loads=[])
    parts[1]['node_ids']=['drawer'];interfaces=[]
    def joint(key,a,b,stiff,offset_b,stack):
        m['connections'].append(dict(id=key,node_a=a,node_b=b,kind=1,dof_mask=sum(1<<i for i,k in enumerate(stiff) if k>0),
                                     axis_x=[1,0,0],local_y_hint=[0,1,0],offset_a_m=[0]*3,offset_b_m=offset_b,stiffness=stiff))
        interfaces.append(dict(id=key,connection_id=key,stack=stack,behavior='linear_elastic',stiffness_basis=configuration['stiffness_basis'] if key.startswith('slide_') else cab['basis'],
                               installation_ref='equivalent_slide_support' if key.startswith('slide_') else 'synthetic_cabinet_mount',
                               installation_conditions='Authored equivalent cabinet-side compliance; individual fastener and internal bearing forces unassessed',capacity_checks=[]))
    for side,sign in [('left',-1),('right',1)]:
        y=sign*g['slide_spacing_m']/2
        for index,px in enumerate((0,g['mount_span_m'])):
            key=side+str(index);point=[px,y,z]
            m['nodes'].append(dict(id=key,xyz_m=point));parts[0]['node_ids'].append(key)
            if cab['support_mode']=='fixed_fixture':m['supports'].append(dict(id='fix_'+key,node=key,dof_mask=63))
            else:
                ground='ground_'+key;m['nodes'].append(dict(id=ground,xyz_m=list(point)));parts[2]['node_ids'].append(ground)
                m['supports'].append(dict(id='fix_'+key,node=ground,dof_mask=63))
                joint('mount_'+key,ground,key,list(cab['mount_stiffness']),[0]*3,['fixture','cabinet'])
            joint('slide_'+key,key,'drawer',list(configuration['slide_stiffness_n_per_m'][side])+[0]*3,[px-x,y,0],['cabinet','drawer'])
        mid='rail_'+side;m['members'].append(dict(id=mid,node_a=side+'0',node_b=side+'1',material='rail_material',section='rail_section',
                                                 local_y_hint=[0,1,0],release_a=0,release_b=0,deflection_limit_m=.005));parts[0]['member_ids'].append(mid)
    payloads=[dict(id=p['id'],part_id='drawer',node='drawer',mass_kg=p['mass_kg'],com_offset_m=list(p['com_m']),basis=p['basis']) for p in [d['drawer'],*d['contents']]]
    if d.get('load_entries'):
        from .observations import entries_for, observed_arm
        by_id = {p['id']:p for p in payloads}
        for entry, obs in entries_for(d,configuration['id']):
            by_id[entry['payload']]['com_offset_m'] = observed_arm(obs)
    a=dict(schema='structural_sim_mounting_assembly_v1',id=configuration['id'],coordinate_system=m['coordinate_system'],reference=deepcopy(d['reference']),
           load_case=dict(id=configuration['id'],description='Independent static drawer configuration at extension %.9g m'%x,basis=configuration['stiffness_basis']),
           parts=parts,interfaces=interfaces,payloads=payloads,model=m)
    validate_mounting(a)
    return a
