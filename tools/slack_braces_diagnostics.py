"""Confidence for the selected unilateral frame, independent of solver success."""
import json,math
from confidence.contract import CONTRACT
from ss4.contracts import require

LIMITS=CONTRACT['limits']

def assess(records):
    energy={};time={};switches={};gravity={}
    for name,record in records.items():
        r=record['result'];scene=json.loads(record['model_text']);request=json.loads(record['request_text'])
        held=[g-c for g,c in zip(r['equilibrium_internal'],r['equilibrium_constraint'])];peak=0.
        for s in r['samples']:
            work=sum(f*(u-u0) for f,u,u0 in zip(held,s['total_u'],r['equilibrium_u']))
            peak=max(peak,abs(s['strain_energy_j']-r['held_energy_j']-work)+s['kinetic_energy_j'])
        ratio=r['maximum_energy_defect_j']/max(peak,LIMITS['energy_defect_absolute_j'])
        energy[name]=dict(relative_defect=ratio,peak_incremental_energy_j=peak,status='within_tolerance' if r['status']=='completed' and ratio<=LIMITS['energy_defect_relative'] else 'not_within_tolerance')
        if name.startswith('static'):
            nodes={n['id']:n for n in scene['nodes']};sections={s['id']:s for s in scene['sections']};materials={m['id']:m for m in scene['materials']};mass=sum(m['mass_kg'] for m in request['masses'])
            for e in scene['members']:
                a,b=nodes[e['node_a']],nodes[e['node_b']];s=sections[e['section']];mass+=materials[e['material']]['density_kg_m3']*s['width_m']*s['height_m']*math.hypot(b['x_m']-a['x_m'],b['y_m']-a['y_m'])
            load=-sum(l['components'][1] for l in scene['loads']);weight_error=load-(mass*9.80665+6000.)
            base=sum(v for dof,v in zip(r['full_order'],r['equilibrium_constraint']) if dof['id'] in ('n00','n01','n02') and dof['component']==1)
            gravity[name]=dict(mass_error_kg=r['mass_kg']-mass,weight_error_n=weight_error,base_balance_error_n=base-load,status='complete' if abs(weight_error)<1e-6 and abs(base-load)<1e-6 and abs(r['mass_kg']-mass)<1e-8 else 'not_complete')
    for coarse,fine in [('1000','500'),('500','250')]:
        x=records['vibration-'+coarse+'us'];y=records['vibration-'+fine+'us'];X,Y=x['result'],y['result']
        require(x['scene_sha256']==y['scene_sha256'] and X['full_order']==Y['full_order'],'Time comparison physical subject/order mismatch')
        qx=json.loads(x['request_text']);qy=json.loads(y['request_text'])
        require(all(qx[k]==qy[k] for k in ('masses','braces','excitation')),'Time comparison mass/brace/force mismatch')
        require(qx.get('brace_inertia','beam')==qy.get('brace_inertia','beam'),'Time comparison inertia formulation mismatch')
        key=coarse+'_'+fine
        if X['status']!='completed' or Y['status']!='completed':time[key]=dict(status='stopped_not_convergence_evidence');continue
        require([s['tick']*qx['dt_s'] for s in X['samples']]==[s['tick']*qy['dt_s'] for s in Y['samples']],'Different physical sample times')
        trans=[i for i,d in enumerate(Y['full_order']) if d['component']<2];peak=difference=0.
        for sx,sy in zip(X['samples'],Y['samples']):
            for i in trans:
                ux=sx['total_u'][i]-X['equilibrium_u'][i];uy=sy['total_u'][i]-Y['equilibrium_u'][i];peak=max(peak,abs(uy));difference=max(difference,abs(ux-uy))
        error=difference/peak if peak else None
        time[key]=dict(relative_motion_difference=error,status='within_tolerance' if error is not None and error<=LIMITS['timestep_translation_relative'] else 'not_within_tolerance')
        a,b=X['final']['brace_switches'],Y['final']['brace_switches'];switches[key]=dict(coarse_count=a,fine_count=b,status='counts_agree' if a==b else 'counts_differ',scope='Accepted internal endpoint counts only; not exact event-time/identity certification')
    return dict(limits=dict(time_motion_relative=LIMITS['timestep_translation_relative'],energy_relative=LIMITS['energy_defect_relative']),gravity=gravity,energy=energy,time=time,switching=switches,scope='Selected fixed-reference mass formulation. No spatial convergence or capacity certificate for the brace law.')
