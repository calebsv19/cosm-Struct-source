"""Physical host/brace comparisons; never match new interior nodes by node ID."""
import json
import numpy as np


def compare(xrecord,yrecord):
    if physical_subject(xrecord)!=physical_subject(yrecord):raise ValueError('Changed physical subject or forcing')
    x,y=xrecord['result'],yrecord['result']
    if x['status']!='completed' or y['status']!='completed':raise ValueError('Stopped cases do not establish convergence')
    if [s['time_s'] for s in x['samples']]!=[s['time_s'] for s in y['samples']]:raise ValueError('Different sample times')
    def data(record):
        r=record['result'];s=json.loads(record['model_text']);indices={(d['id'],d['component']):i for i,d in enumerate(r['full_order'])}
        U=np.array([v['total_u'] for v in r['samples']]);eq=np.array(r['equilibrium_u']);return r,s,indices,U,U-eq
    _,xs,xi,X,DX=data(xrecord);_,ys,yi,Y,DY=data(yrecord)
    host=[k for k in xi if '-p' not in k[0] and k[1]<2]
    if any(k not in yi for k in host):raise ValueError('Changed host geometry')
    error=np.max(abs(DX[:,[xi[k] for k in host]]-DY[:,[yi[k] for k in host]]));scale=np.max(abs(DY[:,[yi[k] for k in host]]));host_motion=float(error/max(1e-30,scale))
    def chain(scene,parent):
        members=sorted([m for m in scene['members'] if m['id'].rsplit('-e',1)[0]==parent],key=lambda m:int(m['id'].rsplit('-e',1)[1]));return [members[0]['node_a']]+[m['node_b'] for m in members]
    braces={};parents=sorted({m['id'].rsplit('-e',1)[0] for m in xs['members'] if m['id'].startswith('brace-')})
    for parent in parents:
        a,b=chain(xs,parent),chain(ys,parent);stations=np.unique(np.r_[np.linspace(0,1,len(a)),np.linspace(0,1,len(b))]);errors=[];total_errors=[];scales=[];total_scales=[]
        for component in (0,1):
            def at(U,ix,nodes):return np.array([np.interp(stations,np.linspace(0,1,len(nodes)),row[[ix[(node,component)] for node in nodes]]) for row in U])
            A,B=at(DX,xi,a),at(DY,yi,b);errors.append(float(np.max(abs(A-B))));scales.append(float(np.max(abs(B))))
            A,B=at(X,xi,a),at(Y,yi,b)
            # Displacements are already relative to shared straight reference
            # geometry; no changing deformed-chord projection in this metric.
            total_errors.append(float(np.max(abs(A-B))));total_scales.append(float(np.max(abs(B))))
        braces[parent]=dict(incremental_material_field_difference_m=max(errors),incremental_material_field_relative=max(errors)/max(1e-30,max(scales)),total_material_field_difference_m=max(total_errors),total_material_field_relative=max(total_errors)/max(1e-30,max(total_scales)))
    def peaks(r):
        values={}
        for m in r['section_envelope']['members']:
            if m['axial_only']:continue
            key=m['id'].rsplit('-e',1)[0];values[key]=max(values.get(key,0),m['maximum_stress_pa'])
        return values
    px,py=peaks(x),peaks(y)
    if px.keys()!=py.keys():raise ValueError('Different beam/column parents')
    stresses={k:abs(px[k]-py[k])/max(1.,py[k]) for k in py}
    return dict(host_incremental_motion_relative=host_motion,beam_column_parent_peak_stress_relative=max(stresses.values()),beam_column_parent_stress_changes=stresses,braces=braces,scope='Stored 4ms material-coordinate displacement fields; public-tick beam/column peak envelopes. Host motion and brace interiors reported separately. No smooth cable/continuous-time certificate.')


def physical_subject(record):
    """Normalize only verified axial subdivision; refuse altered interior loads."""
    import copy,math
    s=copy.deepcopy(json.loads(record['model_text']));q=json.loads(record['request_text']);nodes={n['id']:n for n in s['nodes']};materials={m['id']:m for m in s['materials']};sections={v['id']:v for v in s['sections']};laws={v['member']:v['slack_m'] for v in q['braces']};interior=set();parents=[];expected=set()
    for parent in sorted({m['id'].rsplit('-e',1)[0] for m in s['members'] if m['id'].startswith('brace-')}):
        es=sorted([m for m in s['members'] if m['id'].rsplit('-e',1)[0]==parent],key=lambda m:int(m['id'].rsplit('-e',1)[1]));a,b=es[0]['node_a'],es[-1]['node_b'];inside={m['node_b'] for m in es[:-1]};interior|=inside
        for j,e in enumerate(es):
            if e['material']!=es[0]['material'] or e['section']!=es[0]['section'] or e['id'] not in laws:raise ValueError('Changed distributed-brace assignment')
            if j and es[j-1]['node_b']!=e['node_a']:raise ValueError('Disconnected brace chain')
            start,end=nodes[e['node_a']],nodes[e['node_b']]
            for dim in ('x_m','y_m'):
                for node,station in ((start,j/len(es)),(end,(j+1)/len(es))):
                    if abs(node[dim]-(nodes[a][dim]+station*(nodes[b][dim]-nodes[a][dim])))>1e-12:raise ValueError('Changed reference brace geometry')
            length=math.hypot(end['x_m']-start['x_m'],end['y_m']-start['y_m']);section=sections[e['section']];weight=materials[e['material']]['density_kg_m3']*section['width_m']*section['height_m']*length*9.80665
            for end in ('a','b'):
                key='member-g-'+e['id']+'-'+end;expected.add(key);loads=[l for l in s['loads'] if l['id']==key]
                if len(loads)!=1 or loads[0]['target']!=e['node_'+end] or loads[0]['kind']!='nodal' or any(abs(x-y)>1e-10 for x,y in zip(loads[0]['components'],[0,-weight/2,0,0,0,0])):raise ValueError('Changed or missing distributed gravity allocation')
        parents.append(dict(es[0],id=parent,node_a=a,node_b=b,slack_m=sum(laws[e['id']] for e in es)))
    if any(l['id'].startswith('member-g-brace-') and l['id'] not in expected for l in s['loads']):raise ValueError('Unknown brace gravity')
    if any(l['target'] in interior and l['id'] not in expected for l in s['loads']):raise ValueError('Changed brace-interior load')
    if any(c['node_a'] in interior or c['node_b'] in interior for c in s['connections']):raise ValueError('Changed brace-interior attachment')
    if any(c['node'] in interior and c['dof_mask']!=4 for c in s['supports']):raise ValueError('Physical brace-interior support')
    if any(e['node_a'] in interior or e['node_b'] in interior for e in s['members'] if not e['id'].startswith('brace-')):raise ValueError('Brace interior attached to another member')
    excitation=[]
    for i,n in enumerate(s['nodes']):
        values=q['excitation'][3*i:3*i+3]
        if n['id'] in interior:
            if any(values):raise ValueError('Changed brace-interior forcing')
        else:excitation+=values
    s['nodes']=[n for n in s['nodes'] if n['id'] not in interior];s['members']=[m for m in s['members'] if not m['id'].startswith('brace-')]+parents;s['supports']=[v for v in s['supports'] if v['node'] not in interior];s['loads']=[v for v in s['loads'] if v['id'] not in expected]
    return dict(scene=s,masses=q['masses'],excitation=excitation,dt_s=q['dt_s'],steps=q['steps'],factors=q['factors'],geometry=q['brace_geometry'],inertia=q['brace_inertia'],section_gravity=q['section_gravity_m_s2'])
