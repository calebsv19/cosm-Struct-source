"""Static payload wrench closure and external slide/cabinet demands, not ratings."""
import math
from mounting.document import cross
from ss4.contracts import require


def summarize(d, c, assembly, native):
    geometry=d['geometry'];datum=[c['extension_m'],0,geometry['slide_height_m']]
    masses=[d['drawer'],*d['contents']];mass=sum(p['mass_kg'] for p in masses)
    com=[sum(p['mass_kg']*p['com_m'][i] for p in masses)/mass for i in range(3)]
    applied_force=[mass*g for g in d['acceleration_m_s2']];applied_moment=cross(com,applied_force)
    joints={j['id']:j for j in native['interfaces']};sides=[];all_force=[0.]*3;all_moment=[0.]*3
    strain_energy=0
    for side,sign in [('left',-1),('right',1)]:
        mounts=[];force=[0.]*3;moment=[0.]*3
        for i,px in enumerate((0,geometry['mount_span_m'])):
            j=joints['slide_'+side+str(i)];f=[-v for v in j['force_on_a_local'][:3]]
            arm=[px-datum[0],sign*geometry['slide_spacing_m']/2,0]
            couple=cross(arm,f)
            for n in range(3):force[n]+=f[n];moment[n]+=couple[n]
            energy=.5*sum(a*b for a,b in zip(j['force_on_a_local'],j['relative_displacement']))
            require(energy>=-1e-10,'Negative passive slide energy','invalid_result');strain_energy+=max(0,energy)
            mounts.append(dict(interface_id=j['id'],cabinet_point_m=[px,sign*geometry['slide_spacing_m']/2,geometry['slide_height_m']],
                               force_on_drawer_n=f,relative_displacement=j['relative_displacement'][:3],strain_energy_j=max(0,energy),
                               vertical_state='requires_downward_restraint_on_drawer' if f[2]<-1e-7 else 'upward_support_or_zero',
                               individual_fastener_demand='unassessed'))
        for i in range(3):all_force[i]+=force[i];all_moment[i]+=moment[i]
        hardware=next(s for s in d['slides'] if s['id']==side)
        sides.append(dict(id=side,force_on_drawer_n=force,moment_on_drawer_about_datum_nm=moment,mounts=mounts,hardware=hardware,
                          rating_applicability='unassessed_installation_and_load_conditions',rating_utilization=None))
    force_balance=[all_force[i]+applied_force[i] for i in range(3)]
    moment_balance=[all_moment[i]+applied_moment[i] for i in range(3)]
    force_scale=max(1,math.hypot(*applied_force));moment_scale=max(1,force_scale*(math.hypot(*com)+geometry['mount_span_m']+geometry['slide_spacing_m']))
    require(math.hypot(*force_balance)/force_scale<=1e-8 and math.hypot(*moment_balance)/moment_scale<=1e-8,
            'Independent drawer rigid-body wrench closure failed','invalid_result')
    require(strain_energy<=native['strain_energy_j']*(1+1e-8)+1e-10,'Slide spring energy exceeds native assembled energy','invalid_result')
    cabinet_origin=[geometry['mount_span_m']/2,0,geometry['slide_height_m']]
    applied_about_cabinet=cross([datum[i]+com[i]-cabinet_origin[i] for i in range(3)],applied_force)
    node=next(n for n in native['nodes'] if n['id']=='drawer');u=node['displacement']
    # Linear rigid-body point kinematics: datum motion plus theta cross COM arm.
    com_motion=[u[i]+cross(u[3:],com)[i] for i in range(3)]
    magnitude=math.hypot(*com_motion)
    points=[dict(id='payload_com',local_m=com),dict(id='drawer_back',local_m=[0,0,0]),
            dict(id='front_center',local_m=[geometry['drawer_length_m'],0,0]),
            dict(id='front_left',local_m=[geometry['drawer_length_m'],-geometry['slide_spacing_m']/2,0]),
            dict(id='front_right',local_m=[geometry['drawer_length_m'],geometry['slide_spacing_m']/2,0])]
    for p in points:
        shift=cross(u[3:],p['local_m']);p['displacement_m']=[u[i]+shift[i] for i in range(3)]
        p['translation_m']=math.hypot(*p['displacement_m'])
    maximum=max(p['translation_m'] for p in points)
    total_vertical=sum(s['force_on_drawer_n'][2] for s in sides)
    for side in sides:side['vertical_load_fraction']=None if abs(total_vertical)<1e-10 else side['force_on_drawer_n'][2]/total_vertical
    return dict(id=c['id'],extension_m=c['extension_m'],slide_stiffness_n_per_m=c['slide_stiffness_n_per_m'],stiffness_basis=c['stiffness_basis'],
                payload_mass_kg=mass,payload_com_relative_drawer_m=com,payload_com_world_m=[datum[i]+com[i] for i in range(3)],
                applied_force_n=applied_force,applied_moment_about_drawer_datum_nm=applied_moment,
                applied_moment_about_cabinet_center_nm=applied_about_cabinet,
                drawer_datum_displacement=u,payload_com_displacement_m=com_motion,payload_com_translation_m=magnitude,drawer_response_points=points,maximum_drawer_translation_m=maximum,
                response_displacement_limit_m=d['response_displacement_limit_m'],
                response_displacement_screen='exceeds_authored_limit' if maximum>d['response_displacement_limit_m'] else 'within_authored_limit',
                slides=sides,cabinet_mounts=[j for j in native['interfaces'] if j['id'].startswith('mount_')],
                force_balance_n=force_balance,moment_balance_about_drawer_datum_nm=moment_balance,
                force_balance_relative=math.hypot(*force_balance)/force_scale,moment_balance_relative=math.hypot(*moment_balance)/moment_scale,
                slide_strain_energy_j=strain_energy,total_strain_energy_j=native['strain_energy_j'],
                total_modeled_mass_kg=native['total_modeled_mass_kg'],structural_adequacy='unassessed')


def study_result(d, rows):
    return dict(schema='structural_sim_drawer_result_v1',id=d['id'],reference=d['reference'],geometry=d['geometry'],acceleration_m_s2=d['acceleration_m_s2'],drawer=d['drawer'],contents=d['contents'],cabinet=d['cabinet'],configurations=rows,
                structural_adequacy='unassessed',
                scope='Independent small-displacement static states, rigid drawer and lumped body/contents wrench, effective elastic slide compliance at cabinet mounts. No internal ball/bearing/contact forces, drawer-box panel deformation, travel dynamics, impact, latch, fatigue or physical capacity certification.',
                rating_scope='Hardware ratings and exact conditions are retained as evidence; applicability requires installation/load review. No automatic utilization or conversion from rating to stiffness, no pair-rating duplication or summation.',
                mass_scope='Moving drawer and contents are authored lumped masses; cabinet rails carry density gravity. Slide hardware/fasteners and omitted cabinet panels have no inferred mass.')


def markdown(r):
    lines=['# Drawer support configurations: '+r['id'],'','**Overall structural adequacy: unassessed.**','',r['scope'],'',r['mass_scope'],'',
           '| Configuration | Extension m | Maximum selected-point motion mm | Applied pitch about cabinet N m | Left vertical N | Right vertical N | Motion screen |',
           '|---|---:|---:|---:|---:|---:|---|']
    for c in r['configurations']:
        lines.append('| %s | %.6g | %.6g | %.6g | %.6g | %.6g | %s |' %
                     (c['id'],c['extension_m'],1000*c['maximum_drawer_translation_m'],c['applied_moment_about_cabinet_center_nm'][1],
                      c['slides'][0]['force_on_drawer_n'][2],c['slides'][1]['force_on_drawer_n'][2],c['response_displacement_screen']))
    lines+=['','## External slide support demands','',
            'The motion screen covers the COM, back datum and three front reference points using linear rigid-body kinematics; drawer-box flexure is excluded. Forces below act on the drawer, in global X outward / Y right / Z up. Negative vertical support requires downward restraint on the drawer; it is not an internal bearing or per-screw load.','']
    for c in r['configurations']:
        lines.append('### '+c['id'])
        for s in c['slides']:
            lines.append('- %s: resultant force %s N; moment about drawer datum %s N m; vertical fraction %s.' % (s['id'],s['force_on_drawer_n'],s['moment_on_drawer_about_datum_nm'],s['vertical_load_fraction']))
            for m in s['mounts']:lines.append('  - %s: force %s N; %s.' % (m['interface_id'],m['force_on_drawer_n'],m['vertical_state']))
    lines+=['','## Hardware evidence and limits','',r['rating_scope'],'']
    for s in r['configurations'][0]['slides']:
        h=s['hardware'];v=h['rating']
        lines.append('- %s: %s, %s, length %.6g m; mounting %s: %s. Rating %s, %.6g N, scope %s. Source: %s. Conditions: %s.' %
                     (s['id'],h['hardware_ref'],h['orientation'],h['member_length_m'],h['mounting_ref'],h['installation_conditions'],v['status'],v['rated_load_n'],v['scope'],v['source'],v['conditions']))
    lines+=['','Study result.json contains wrench closure, drawer pose/COM motion, slide compliance and cabinet mounting reactions. Each cases/<configuration> is a complete native-backed mounting bundle.','']
    return '\n'.join(lines)
