"""Drive/read existing native dynamic owners; no app-local integration."""
import math
from fractions import Fraction
from mounting.document import cross
from ss4.contracts import encode,require
from .author import baseline_arguments,support_motions


def indices(b,node):
    table={v['component']:i for i,v in enumerate(b['full_order']) if v['kind']==0 and v['id']==node}
    require(set(table)==set(range(6)),'Missing physical six-coordinate node','invalid_result')
    return [table[i] for i in range(6)]


def expand(b,vector):
    return [sum(vector[int(i)]*x for i,x in row) for row in b['expansion']]


def mass_gravity_check(d,c,model,masses,b,static):
    density=d['static_study']['cabinet']['material']['density_kg_m3'];area=d['static_study']['cabinet']['section']['area_m2']
    expected=sum(p['mass_kg'] for p in masses)+2*density*area*d['static_study']['geometry']['mount_span_m']
    require(abs(b['mass_kg']-expected)<=1e-9*max(1,expected),'Dynamic mass ledger mismatch','invalid_result')
    u=expand(b,b['u']);actual=next(n['displacement'] for n in static['nodes'] if n['id']=='drawer')
    error=max(abs(u[i]-x) for i,x in zip(indices(b,'drawer'),actual))
    require(error<=1e-9,'Dynamic preload and static gravity equilibrium disagree','invalid_result')
    return dict(dynamic_mass_kg=b['mass_kg'],expected_body_contents_and_rail_mass_kg=expected,
                preload_static_displacement_difference=error,gravity_scope='Explicit moving-body wrenches once; density rail gravity once; attached inertia adds no gravity')


def sample(b,model,snapshot,origin,L):
    full=snapshot['full'];fields=snapshot['inspection'];state=snapshot['checkpoint']['state']
    body=[full['u'][i] for i in indices(b,'drawer')]
    first=model['supports'][0]['node'];base=[full['u'][i] for i in indices(b,first)[:3]]
    delta=[body[i]-origin[i]-(base[i] if i<3 else 0) for i in range(6)]
    xyz={n['id']:n['xyz_m'] for n in model['nodes']};wrench=[0.]*6
    for support in model['supports']:
        p=xyz[support['node']];v=[full['constraint'][i] for i in indices(b,support['node'])]
        arm=[p[i]-(L/2 if i==0 else (p[2] if i==2 else 0)) for i in range(3)]
        moment=cross(arm,v[:3])
        for i in range(3):wrench[i]+=v[i];wrench[i+3]+=v[i+3]+moment[i]
    joints=[j for j in fields['connections'] if j['id'].startswith(('slide_','mount_'))]
    return dict(tick=state['tick'],time_s=state['time_s'],body_u=body,relative_increment=delta,
                body_v=[full['v'][i] for i in indices(b,'drawer')],body_a=[full['a'][i] for i in indices(b,'drawer')],
                support_wrench=wrench,elastic_connection_forces={j['id']:j['force_on_a_local'] for j in joints},
                projected_relative_residual=full['projected_relative_residual'],
                full_energy_balance_j=state['full_energy_balance_j'],support_quadrature_defect_j=state['support_quadrature_defect_j'],
                full_dissipated_work_j=state['full_dissipated_work_j'],full_kinetic_energy_j=state['full_kinetic_energy_j'],
                full_strain_energy_j=state['full_strain_energy_j'],support_work_j=state['support_work_j'],applied_work_j=state['applied_work_j'])


def trajectory(native,d,path,model,masses,b,denominator):
    steps=int(Fraction(str(d['integration']['duration_s']))*denominator)
    args=baseline_arguments(d,path,masses);args.pop('mode_count')
    args.update(expected_tick=0,period=dict(numerator=1,denominator=denominator),steps=steps,support_motions=support_motions(d,model))
    native.call('dynamic_open',args)
    first=native.call('dynamic_read',dict(expected_tick=0,forces=True,inspection=True))
    origin=[first['full']['u'][i] for i in indices(b,'drawer')];L=d['static_study']['geometry']['mount_span_m']
    rows=[sample(b,model,first,origin,L)]
    for tick in range(1,steps+1):
        native.call('dynamic_advance',dict(expected_tick=tick-1,ticks=1))
        reply=native.call('dynamic_read',dict(expected_tick=tick,forces=True,inspection=True))
        require(reply['logical_time']['seconds_numerator']*denominator==tick*reply['logical_time']['seconds_denominator'],
                'Native logical time differs from requested exact grid','invalid_result')
        rows.append(sample(b,model,reply,origin,L))
    checkpoint=reply['checkpoint'];native.call('dynamic_close',dict(expected_tick=steps))
    return dict(step_denominator=denominator,steps=steps,rows=rows,final_checkpoint=checkpoint)
