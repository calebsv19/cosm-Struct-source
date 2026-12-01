"""Reference elastic gravity-bubble recovery for diagnostics, not integration.

Adds the uniform-load particular solution to native homogeneous member stress.
It is exact for the linear static reference beam, a bounded recovery estimate
for this corotational/fixed-reference-mass trajectory. Native energy/forces and
raw stresses are retained; no claim of strong dynamic section equilibrium.
"""
import copy,math
import numpy as np

def polynomial_extrema(axial,moment,area,modulus):
    best=0.;at=0.;end=0.
    for side in (-1,1):
        p=np.array([axial[0]/area+side*moment[0]/modulus,axial[1]/area+side*moment[1]/modulus,side*moment[2]/modulus]);locations=[0.,1.]
        if p[2]!=0:
            x=-p[1]/(2*p[2])
            if 0<x<1:locations.append(float(x))
        for x in locations:
            stress=abs(p[0]+x*(p[1]+x*p[2]))
            if x in (0.,1.):end=max(end,stress)
            if stress>best:best=stress;at=x
    return best,at,end

def recover(scene,result,projection):
    output=copy.deepcopy(result);nodes={n['id']:n for n in scene['nodes']};members={e['id']:e for e in scene['members']};sections={s['id']:s for s in scene['sections']};compiled={e['id']:e['local_equivalent_gravity'] for e in projection['members']};envelope={};bound=0.
    for sample in output['samples']:
        for field in sample['members']:
            e=members[field['id']];a,b=nodes[e['node_a']],nodes[e['node_b']];L=math.hypot(b['x_m']-a['x_m'],b['y_m']-a['y_m']);sec=sections[e['section']];A=sec['width_m']*sec['height_m'];S=A*sec['height_m']/6;local=compiled[e['id']];qx=(local[0]+local[3])/L;qy=(local[1]+local[4])/L;Ma,Mb=field['end_moment_nm'];N=field['axial_force_n']
            axial=[N+qx*L/2,-qx*L];moment=[-Ma+qy*L*L/12,Ma+Mb-qy*L*L/2,qy*L*L/2]
            peak,station,end=polynomial_extrema(axial,moment,A,S);field['raw_energy_end_stress_pa']=field['max_end_stress_pa'];field['gravity_enhanced_end_stress_pa']=end;field['gravity_enhanced_section_stress_pa']=peak;field['gravity_enhanced_station']=station
            # Legacy comparator accepts one scalar stress envelope; only this
            # unsealed analysis view uses the enhanced metric under that key.
            field['max_end_stress_pa']=peak;parent=e['id'].rsplit('-e',1)[0];envelope[parent]=max(envelope.get(parent,0.),peak)
            bound=max(bound,abs(qx)*L/(2*A)+abs(qy)*L*L/(12*S))
    return output,dict(maximum_gravity_bubble_stress_bound_pa=bound,sampled_parent_section_peak_pa=envelope,scope='Reference uniform-gravity particular stress; independent raw native-end and enhanced section comparisons both graded. No dynamic-inertia bubble, physical capacity or between-sample peak certificate.')
