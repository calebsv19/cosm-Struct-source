"""Observable differences, not extrapolated continuum/error certificates."""
import json
import numpy as np
from .geometry import interpolate

def subjects(a,b):
    sa,sb=json.loads(a['model_text']),json.loads(b['model_text']);ra,rb=json.loads(a['request_text']),json.loads(b['request_text'])
    def physical(scene,request):
        nodes={n['id']:n for n in scene['nodes']};elements={}
        for e in scene['members']:elements.setdefault(e['id'].rsplit('-e',1)[0],[]).append(e)
        members={}
        for parent,rows in elements.items():
            rows.sort(key=lambda e:int(e['id'].rsplit('-e',1)[1]));first,last=rows[0],rows[-1]
            members[parent]=[first['node_a'],last['node_b'],first['material'],first['section']]
            if any((e['material'],e['section'])!=(first['material'],first['section']) for e in rows):raise ValueError('Changed element material/section')
            a,b=nodes[first['node_a']],nodes[last['node_b']]
            for i,e in enumerate(rows):
                if e.get('release_a') or e.get('release_b'):raise ValueError('Released members outside confidence scope')
                for end,station in (('node_a',i/len(rows)),('node_b',(i+1)/len(rows))):
                    q=nodes[e[end]]
                    if max(abs(q[k]-(a[k]+station*(b[k]-a[k]))) for k in ('x_m','y_m'))>1e-10:raise ValueError('Changed parent geometry is not pure mesh refinement')
        forces={n['id']:request['excitation'][3*i:3*i+3] for i,n in enumerate(scene['nodes']) if any(request['excitation'][3*i:3*i+3])}
        return dict(profile=scene['profile'],length_unit=scene['length_unit'],panels=scene['panels'],members=members,materials=scene['materials'],sections=scene['sections'],loads=scene['loads'],connections=scene['connections'],supports=scene['supports'],masses=request['masses'],forces=forces,gravity=scene['gravity_m_s2'],boundary_nodes={name:nodes[name] for name in sorted({v for row in members.values() for v in row[:2]}|{s['node'] for s in scene['supports']})})
    if physical(sa,ra)!=physical(sb,rb):raise ValueError('Convergence subjects differ in physical model/loads/mass/excitation')
    if a['native']['binary_sha256']!=b['native']['binary_sha256']:raise ValueError('Convergence subjects use different numerical binaries')
    return sa,sb

def parent_history(result):
    histories={};joints={}
    for s in result['samples']:
        at={}
        for e in s['members']:
            parent=e['id'].rsplit('-e',1)[0];at[parent]=max(at.get(parent,0.),e['max_end_stress_pa'])
        for name,value in at.items():histories.setdefault(name,[]).append(value)
        for e in s['connections']:joints.setdefault(e['id'],[]).append(e['force'][2])
    return histories,joints

def normalized(a,b):
    a,b=np.asarray(a),np.asarray(b);scale=float(np.max(abs(b)));difference=float(np.max(abs(a-b)))
    return difference/scale if scale>1e-20 else (0. if difference<=1e-20 else None)

def compare(a,b,limits,kind):
    sa,sb=subjects(a,b);ra,rb=a['result'],b['result']
    if ra.get('status')!='completed' or rb.get('status')!='completed':return dict(status='incomplete')
    ta=np.array([s['time_s'] for s in ra['samples']]);tb=np.array([s['time_s'] for s in rb['samples']])
    if ta.shape!=tb.shape or np.max(abs(ta-tb))>1e-12:raise ValueError('Convergence samples are not on the same physical time grid')
    qa=np.array([s['total_u'] for s in ra['samples']])-ra['equilibrium_u'];qb=np.array([s['total_u'] for s in rb['samples']])-rb['equilibrium_u'];mapped=interpolate(sa,ra,qa,sb,rb)
    trans=[i for i,d in enumerate(rb['full_order']) if d['component']<2];difference=normalized(mapped[:,trans],qb[:,trans]);sa_fields,ja=parent_history(ra);sb_fields,jb=parent_history(rb)
    stress={k:normalized(sa_fields[k],v) for k,v in sb_fields.items()};joints={k:normalized(ja[k],v) for k,v in jb.items()};stress_max=max((v if v is not None else float('inf') for v in stress.values()),default=0);joint_max=max((v if v is not None else float('inf') for v in joints.values()),default=0)
    prefix='mesh' if kind=='mesh' else 'timestep';ok=difference is not None and difference<=limits[prefix+'_translation_relative'] and stress_max<=limits[prefix+'_stress_relative'] and joint_max<=limits[prefix+'_joint_moment_relative']
    roof=[i for i,d in enumerate(rb['full_order']) if d['id'] in ('n20','n21','n22') and d['component']==0];roof_difference=normalized(np.mean(mapped[:,roof],axis=1),np.mean(qb[:,roof],axis=1))
    equilibrium_mapped=interpolate(sa,ra,np.array(ra['equilibrium_u']),sb,rb)
    return dict(status='within_tolerances' if ok else 'needs_refinement',translation_relative_difference=difference,roof_mean_relative_difference=roof_difference,static_equilibrium_translation_relative_difference=normalized(equilibrium_mapped[trans],np.array(rb['equilibrium_u'])[trans]),member_end_stress_relative_differences=stress,joint_moment_relative_differences=joints,maximum_member_stress_relative_difference=None if not np.isfinite(stress_max) else stress_max,maximum_joint_moment_relative_difference=None if not np.isfinite(joint_max) else joint_max,samples_compared=len(ta),scope='Successive discrete solution differences on identical retained times. Motion uses reference-Hermite interpolation; local stresses are physical-parent end-stress envelopes. No continuum error estimate or between-sample extrema certification.')
