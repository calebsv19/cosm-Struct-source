"""Physical-parent stress convergence with explicit subject and trace checks."""
import copy
import json
import math
import numpy as np
from braced_frame_assembly import encoded
from confidence.convergence import subjects
from confidence.geometry import interpolate
from ss4.contracts import require

LIMITS=dict(stress_relative=.05,motion_relative=.02,time_stress_relative=.005,time_motion_relative=.002,moment_closure_relative=.001)


def parents(scene):
    out={}
    for member in scene['members']:out.setdefault(member['id'].rsplit('-e',1)[0],[]).append(member)
    for rows in out.values():rows.sort(key=lambda e:int(e['id'].rsplit('-e',1)[1]))
    return out


def gravity_subject(record):
    """Verify generated allocations before removing their mesh-specific IDs."""
    scene=json.loads(record['model_text']);q=json.loads(record['request_text']);nodes={n['id']:n for n in scene['nodes']};sections={s['id']:s for s in scene['sections']};materials={m['id']:m for m in scene['materials']};loads={l['id']:l for l in scene['loads']}
    require(len(loads)==len(scene['loads']),'Duplicate gravity/load ID')
    require(q.get('brace_inertia')=='linear' and q.get('section_gravity_m_s2')==[0.,-9.80665],'Wrong section/inertia subject')
    braces={law['member'] for law in q['braces']};expected_ids=set();total=0.
    for e in scene['members']:
        a,b=nodes[e['node_a']],nodes[e['node_b']];dx=b['x_m']-a['x_m'];dy=b['y_m']-a['y_m'];L=math.hypot(dx,dy);s=sections[e['section']];mass=materials[e['material']]['density_kg_m3']*s['width_m']*s['height_m']*L;total+=mass
        for end in ('a','b'):
            name='member-g-'+e['id']+'-'+end;expected_ids.add(name);require(name in loads,'Missing member gravity allocation')
            couple=0. if e['id'] in braces else -mass*9.80665*dx/12
            value=[0.,-mass*9.80665/2,couple if end=='a' else -couple,0.,0.,0.];load=loads[name]
            require(load['target']==e['node_'+end] and load['kind']=='nodal' and load.get('pressure_pa',0)==0,'Changed member gravity target/kind')
            require(max(abs(x-y) for x,y in zip(load['components'],value))<1e-8 and len(load['components'])==6,'Changed member gravity force/couple')
    require({name for name in loads if name.startswith('member-g-')}==expected_ids,'Unknown member-gravity allocation')
    total+=sum(m['mass_kg'] for m in q['masses']);require(abs(record['result']['mass_kg']-total)<1e-8,'Changed mass inventory')
    scene['loads']=[l for l in scene['loads'] if l['id'] not in expected_ids]
    normalized=copy.copy(record);normalized['model_text']=encoded(scene).decode();return normalized


def equivalent(a,b,kind):
    sa,sb=subjects(gravity_subject(a),gravity_subject(b));qa,qb=json.loads(a['request_text']),json.loads(b['request_text'])
    for key in ('masses','braces','brace_inertia','section_gravity_m_s2'):require(qa[key]==qb[key],'Changed mesh subject '+key)
    require(abs(qa['steps']*qa['dt_s']-qb['steps']*qb['dt_s'])<1e-12,'Changed duration')
    if kind=='mesh':require(qa['dt_s']==qb['dt_s'] and qa['factors']==qb['factors'],'Mesh comparison changed time forcing')
    else:require(a['scene_sha256']==b['scene_sha256'],'Time comparison changed spatial model')
    for q in (qa,qb):
        if q['steps']>1:
            expected=[math.sin(2*math.pi*((j+1)*q['dt_s'])/.24)**3 if (j+1)*q['dt_s']<.24 else 0. for j in range(q['steps'])]
            require(q['factors']==expected,'Changed physical forcing schedule')
    return sa,sb


def parent_peaks(record):
    scene=json.loads(record['model_text']);groups=parents(scene);lookup={m['id']:(p,i,len(rows)) for p,rows in groups.items() for i,m in enumerate(rows)};peaks={}
    for row in record['result']['section_envelope']['members']:
        if row['axial_only']:continue
        p,index,count=lookup[row['id']];candidate=dict(row,parent=p,parent_station=(index+row['stress_station'])/count)
        if p not in peaks or candidate['maximum_stress_pa']>peaks[p]['maximum_stress_pa']:peaks[p]=candidate
    return peaks


def traces(rows,sections,snapshot,station):
    """Two material traces at interfaces. Never average away a discontinuity."""
    count=len(rows);position=station*count;selected=[i for i in range(count) if i-1e-10<=position<=i+1+1e-10]
    require(bool(selected),'Missing material station');values=[]
    for i in selected:
        e=rows[i];s=min(1.,max(0.,position-i));r=snapshot[e['id']];sec=sections[e['section']];area=sec['width_m']*sec['height_m'];modulus=area*sec['height_m']/6
        N=np.polynomial.polynomial.polyval(s,r['normal_n']);M=np.polynomial.polynomial.polyval(s,r['moment_nm']);values.append([N/area-M/modulus,N/area+M/modulus])
    return np.array([values[0],values[-1]])


def compare(a,b,kind='mesh'):
    sa,sb=equivalent(a,b,kind);ra,rb=a['result'],b['result'];require(ra['status']==rb['status']=='completed','Stopped case cannot qualify convergence')
    ta=np.array([s['time_s'] for s in ra['samples']]);tb=np.array([s['time_s'] for s in rb['samples']]);require(ta.shape==tb.shape and max(abs(ta-tb))<1e-12,'Different physical sample grid')
    pa,pb=parent_peaks(a),parent_peaks(b);require(set(pa)==set(pb),'Changed physical beam/column set')
    ga,gb=parents(sa),parents(sb);seca={s['id']:s for s in sa['sections']};secb={s['id']:s for s in sb['sections']};peak_diff={};field_diff={};peak_migration={}
    for parent in pa:
        denominator=max(1.,pb[parent]['maximum_stress_pa']);peak_diff[parent]=abs(pa[parent]['maximum_stress_pa']-pb[parent]['maximum_stress_pa'])/denominator
        peak_migration[parent]=dict(coarse_station=pa[parent]['parent_station'],fine_station=pb[parent]['parent_station'],coarse_time_s=pa[parent]['stress_time_s'],fine_time_s=pb[parent]['stress_time_s'])
        boundaries=sorted(set([j/len(ga[parent]) for j in range(len(ga[parent])+1)]+[j/len(gb[parent]) for j in range(len(gb[parent])+1)]));worst=0.
        intervals=[]
        for left,right in zip(boundaries,boundaries[1:]):
            mid=(left+right)/2;ia=min(len(ga[parent])-1,int(mid*len(ga[parent])));ib=min(len(gb[parent])-1,int(mid*len(gb[parent])))
            intervals.append((left,right,ia,ib))
        for x,y in zip(ra['samples'],rb['samples']):
            xa={m['id']:m for m in x['sections']};yb={m['id']:m for m in y['sections']}
            for left,right,ia,ib in intervals:
                for face in (-1,1):
                    polynomials=[]
                    for rows,sections,fields,index in [(ga[parent],seca,xa,ia),(gb[parent],secb,yb,ib)]:
                        e=rows[index];r=fields[e['id']];sec=sections[e['section']];area=sec['width_m']*sec['height_m'];modulus=area*sec['height_m']/6
                        stress=np.polynomial.Polynomial(r['normal_n'])/area+face*np.polynomial.Polynomial(r['moment_nm'])/modulus
                        material=np.polynomial.Polynomial([left*len(rows)-index,(right-left)*len(rows)]);polynomials.append(stress(material))
                    difference=polynomials[0]-polynomials[1];roots=difference.deriv().roots();locations=[0.,1.]+[float(z.real) for z in roots if abs(z.imag)<1e-8 and 0<z.real<1]
                    worst=max(worst,float(np.max(abs(difference(locations)))))
        field_diff[parent]=worst/denominator
    X=np.array([s['total_u'] for s in ra['samples']])-np.array(ra['equilibrium_u']);Y=np.array([s['total_u'] for s in rb['samples']])-np.array(rb['equilibrium_u']);XI=interpolate(sa,ra,X,sb,rb);trans=[i for i,d in enumerate(rb['full_order']) if d['component']<2];den=float(np.max(abs(Y[:,trans])));motion=float(np.max(abs(XI[:,trans]-Y[:,trans])))/den if den else 0.
    held=interpolate(sa,ra,np.array(ra['equilibrium_u']),sb,rb);held_scale=float(np.max(abs(np.array(rb['equilibrium_u'])[trans])));held_error=float(np.max(abs(held[trans]-np.array(rb['equilibrium_u'])[trans])))/held_scale if held_scale else 0.
    limit=LIMITS['stress_relative'] if kind=='mesh' else LIMITS['time_stress_relative'];motion_limit=LIMITS['motion_relative'] if kind=='mesh' else LIMITS['time_motion_relative'];worst_peak=max(peak_diff,key=peak_diff.get);worst_field=max(field_diff,key=field_diff.get)
    return dict(status='within_tolerance' if max(peak_diff.values())<=limit and max(field_diff.values())<=limit and motion<=motion_limit and held_error<=LIMITS['motion_relative'] else 'needs_refinement',maximum_parent_peak_relative_difference=peak_diff[worst_peak],worst_peak_parent=worst_peak,maximum_parent_field_relative_difference=field_diff[worst_field],worst_field_parent=worst_field,motion_relative_difference=motion,held_translation_relative_difference=held_error,parent_peak_differences=peak_diff,parent_field_differences=field_diff,peak_migration=peak_migration,limits=dict(stress_relative=limit,motion_relative=motion_limit),scope='Physical-parent all-public-tick envelopes and signed fiber polynomial-difference extrema over overlapping material intervals at stored times. Spatial interfaces retain both traces; no continuum/extrapolated error or between-time certificate.')


def integrity(record):
    gravity_subject(record);r=record['result'];q=json.loads(record['request_text']);require(r['status']=='completed' and r['completed_ticks']==q['steps'],'Incomplete section history');require(r['section_envelope']['observations']==q['steps']+1,'Missing public-tick observations')
    beams=[m for m in r['section_envelope']['members'] if not m['axial_only']];force=max(m['force_end_closure_n'] for m in beams);moment=max(m['moment_end_closure_nm']/max(1.,m['maximum_moment_nm']) for m in beams)
    held=np.array(r['equilibrium_internal'])-np.array(r['equilibrium_constraint']);u0=np.array(r['equilibrium_u']);peak=0.
    for s in r['samples']:
        energy=s['strain_energy_j']-r['held_energy_j']-float(held@(np.array(s['total_u'])-u0));peak=max(peak,abs(energy)+s['kinetic_energy_j'])
    relative=r['maximum_energy_defect_j']/max(peak,1e-10);base=sum(v for d,v in zip(r['full_order'],r['equilibrium_constraint']) if d['id'] in ('n00','n01','n02') and d['component']==1);scene=json.loads(record['model_text']);weight=-sum(l['components'][1] for l in scene['loads']);balance=abs(base-weight)
    return dict(status='within_tolerance' if force<=1e-6 and moment<=LIMITS['moment_closure_relative'] and relative<=1e-4 and balance<=1e-6 else 'needs_attention',force_closure_n=force,moment_closure_relative=moment,energy_defect_relative=relative,gravity_reaction_error_n=balance,free_coordinates=r['free_coordinates'],mass_kg=r['mass_kg'],brace_constitutive_warnings=[m['id'] for m in r['section_envelope']['members'] if m['axial_constitutive_warning']])
