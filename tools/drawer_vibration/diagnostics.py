"""Selected-quantity numerical confidence; no physical capacity or life prediction."""
import itertools
import math
from mounting.document import cross
from ss4.contracts import require
from .engine import expand,indices


def norm(values):return math.sqrt(sum(x*x for x in values))


def weighted_motion(row,L):return row['relative_increment'][:3]+[L*x for x in row['relative_increment'][3:]]


def checks(run):
    rows=run['rows'];initial=rows[0]['full_strain_energy_j'];prior=0;energy_error=0;raw_error=0
    for r in rows:
        diss=r['full_dissipated_work_j'];require(diss>=prior-1e-11,'Passive dissipation decreased','invalid_result');prior=diss
        scale=max(1e-9,abs(r['full_strain_energy_j']-initial)+r['full_kinetic_energy_j'],abs(r['support_work_j'])+abs(r['applied_work_j'])+abs(diss))
        energy_error=max(energy_error,abs(r['full_energy_balance_j']-r['support_quadrature_defect_j'])/scale)
        raw_error=max(raw_error,abs(r['full_energy_balance_j'])/scale)
    residual=max(r['projected_relative_residual'] for r in rows)
    require(residual<=1e-8 and energy_error<=1e-6,'Native residual/energy confidence screen failed','invalid_result')
    return dict(maximum_projected_residual=residual,maximum_energy_error_after_support_quadrature=energy_error,
                maximum_raw_full_energy_balance_relative=raw_error,dissipated_work_j=prior,
                energy_scope='Native full physical ledger; support quadrature defect retained separately; global Rayleigh damping is not per-joint material dissipation')


def comparison(coarse,fine,L):
    require(fine['step_denominator']==2*coarse['step_denominator'],'Non-nested time grids','invalid_result')
    motion_scale=max(1e-9,max(norm(weighted_motion(r,L)) for r in fine['rows']))
    force0=fine['rows'][0]['support_wrench']
    def force(r):return [r['support_wrench'][i]-force0[i] for i in range(3)]+[(r['support_wrench'][i]-force0[i])/L for i in range(3,6)]
    force_scale=max(1e-6,max(norm(force(r)) for r in fine['rows']))
    dm=df=dc=0
    connection_scale=max(1e-6,max(norm([x-y for x,y in zip(r['elastic_connection_forces'][key][:3],fine['rows'][0]['elastic_connection_forces'][key][:3])])
                                for r in fine['rows'] for key in r['elastic_connection_forces']))
    for a,b in zip(coarse['rows'],fine['rows'][::2]):
        dm=max(dm,norm([x-y for x,y in zip(weighted_motion(a,L),weighted_motion(b,L))]))
        df=max(df,norm([x-y for x,y in zip(force(a),force(b))]))
        for key in a['elastic_connection_forces']:
            dc=max(dc,norm([x-y for x,y in zip(a['elastic_connection_forces'][key][:3],b['elastic_connection_forces'][key][:3])]))
    ratios=[dm/motion_scale,df/force_scale,dc/connection_scale]
    return dict(coarse_denominator=coarse['step_denominator'],fine_denominator=fine['step_denominator'],
                maximum_body_motion_difference_m=dm,relative_body_motion_difference=ratios[0],
                relative_incremental_support_wrench_difference=ratios[1],relative_incremental_connection_force_difference=ratios[2],
                screen='pass' if max(ratios)<=.01 else 'needs_refinement',threshold_relative=.01,
                scope='Adjacent nested-grid common-tick differences for body translation/length-scaled rotation and incremental support/elastic-connection forces; not continuous maxima or a continuum proof')


def peaks(d,run):
    L=d['static_study']['geometry']['drawer_length_m'];first=run['rows'][0];max_motion=0
    for r in run['rows']:
        u=r['relative_increment']
        for p in ([0,0,0],[L,0,0],[L,-d['static_study']['geometry']['slide_spacing_m']/2,0],[L,d['static_study']['geometry']['slide_spacing_m']/2,0]):
            rot=cross(u[3:],p);max_motion=max(max_motion,norm([u[i]+rot[i] for i in range(3)]))
    envelopes={}
    for key in first['elastic_connection_forces']:
        values=[r['elastic_connection_forces'][key] for r in run['rows']]
        envelopes[key]=dict(minimum_local=[min(v[i] for v in values) for i in range(6)],
                            maximum_local=[max(v[i] for v in values) for i in range(6)],
                            maximum_total_force_n=max(norm(v[:3]) for v in values),
                            maximum_incremental_force_n=max(norm([v[i]-values[0][i] for i in range(3)]) for v in values),
                            maximum_total_moment_nm=max(norm(v[3:]) for v in values))
    return dict(elastic_connection_envelopes=envelopes,maximum_sampled_incremental_relative_drawer_point_motion_m=max_motion,
                maximum_sampled_incremental_base_force_n=max(norm([r['support_wrench'][i]-first['support_wrench'][i] for i in range(3)]) for r in run['rows']),
                maximum_sampled_total_base_force_n=max(norm(r['support_wrench'][:3]) for r in run['rows']))


def mode_tracks(previous,current,masses):
    """Payload kinetic MAC in common COM/world-axis coordinates; rail metric excluded."""
    def physical(b,mode):
        full=expand(b,mode['reduced_vector'])
        return [[full[i] for i in indices(b,p['node'])] for p in masses]
    def inner(a,b):
        return sum(p['mass_kg']*sum(x*y for x,y in zip(u[:3],v[:3]))+
                   sum(u[i+3]*p['inertia_kg_m2'][3*i+j]*v[j+3] for i in range(3) for j in range(3))
                   for p,u,v in zip(masses,a,b))
    a=[physical(previous,m) for m in previous['modes']];b=[physical(current,m) for m in current['modes']]
    scores=[[max(0,min(1,inner(u,v)**2/(inner(u,u)*inner(v,v)))) if inner(u,u)*inner(v,v)>1e-24 else 0 for v in b] for u in a]
    best=max(itertools.permutations(range(len(b))),key=lambda order:sum(scores[i][j] for i,j in enumerate(order)))
    rows=[]
    for i,j in enumerate(best):
        frequencies=[m['frequency_hz'] for m in current['modes']]
        near=any(k!=j and abs(f-frequencies[j])/frequencies[j]<.01 for k,f in enumerate(frequencies))
        prior_frequencies=[m['frequency_hz'] for m in previous['modes']]
        near=near or any(k!=i and abs(f-prior_frequencies[i])/prior_frequencies[i]<.01 for k,f in enumerate(prior_frequencies))
        rows.append(dict(previous_mode=i,current_mode=j,payload_kinetic_mac=scores[i][j],
                         status='ambiguous_near_frequency_cluster' if near else ('matched' if scores[i][j]>=.8 else 'low_correspondence')))
    return dict(matches=rows,scope='Six-mode one-to-one maximum summed payload kinetic MAC; same body masses/tensors, moving COM coordinates; rail kinetic metric excluded, close-frequency clusters not uniquely identified')
