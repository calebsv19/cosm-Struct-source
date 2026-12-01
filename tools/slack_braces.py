#!/usr/bin/env python3
"""Same physical frame with axial-only unilateral braces; sealed headless study."""
import argparse,copy,json,math
from pathlib import Path
from confidence.frame import model as skeleton,inventory
from brace_gravity.author import project,apply,identity as gravity_identity
from loaded_braced_assembly import excitation,read_record
from nonlinear_braced_assembly import execute
from braced_frame_assembly import encoded
from ss4.contracts import digest,require
from ss4.storage import Workspace
from slack_braces_diagnostics import assess


def model(segments=5):
    scene,masses=skeleton(1);nodes={n['id']:n for n in scene['nodes']};members=[]
    for e in scene['members']:
        count=1 if e['id'].startswith('brace-') else segments
        parent=e['id'].rsplit('-e',1)[0];a,b=nodes[e['node_a']],nodes[e['node_b']];chain=[a['id']]
        for j in range(1,count):
            name=f'{parent}-n{j}';scene['nodes'].append(dict(id=name,x_m=a['x_m']+(b['x_m']-a['x_m'])*j/count,y_m=a['y_m']+(b['y_m']-a['y_m'])*j/count));chain.append(name)
        chain.append(b['id'])
        for j in range(count):members.append(dict(e,id=f'{parent}-e{j+1}',node_a=chain[j],node_b=chain[j+1]))
    scene['members']=members;return scene,masses


def weighted(scene,masses,gravity):
    scene=copy.deepcopy(scene);projection=project(gravity,scene);scene,ledger,_=apply(scene,masses,projection)
    # Axial-only brace gravity uses its reference-linear translational shape:
    # half weight at each endpoint, no bending couples. Beams retain Hermite load.
    weights=inventory(scene,masses);braces={e['id']:e for e in scene['members'] if e['id'].startswith('brace-')}
    for name,e in braces.items():
        for end in ('a','b'):
            load=next(l for l in scene['loads'] if l['id']=='member-g-'+name+'-'+end)
            load['components']=[0,-weights['member:'+name]*9.80665/2,0,0,0,0]
    return scene


def request(scene,masses,dt=.001,duration=.001,scale=5.,gap=0.):
    steps=round(duration/dt)
    # Smooth signed forcing, exactly at rest initially and after 0.24s.
    def pulse(t):return math.sin(2*math.pi*t/.24)**3 if t<.24 else 0.
    return dict(masses=masses,excitation=excitation(scene,scale),dt_s=dt,steps=steps,sample_every=max(1,round(.004/dt)),braces=[dict(member=e['id'],slack_m=gap) for e in scene['members'] if e['id'].startswith('brace-')],factors=[pulse((j+1)*dt) for j in range(steps)])


def binding(binary):
    binary=Path(binary).resolve();p=binary.parent.parent/'slack_identity.json';r=json.loads(p.read_text())
    require(digest(binary.read_bytes())==r['binary_sha256'],'Slack binary changed')
    require(all(digest(Path(f).read_bytes())==h for f,h in r['inputs'].items()),'Slack native source changed')
    return dict(binary_sha256=r['binary_sha256'],input_manifest_sha256=digest(p.read_bytes()))


def summary(r):
    eq=r['samples'][0];base=[i for i,x in enumerate(r['full_order']) if x['component']==1 and x['id'] in ('n00','n01','n02')]
    roof=[i for i,x in enumerate(r['full_order']) if x['component']==0 and x['id'] in ('n20','n21','n22')]
    return dict(status=r['status'],roof_mean_ux_m=sum(eq['total_u'][i] for i in roof)/3,free_coordinates=r['free_coordinates'],mass_kg=r['mass_kg'],base_reaction_n=[eq['constraint'][i] for i in base],total_base_reaction_n=sum(eq['constraint'][i] for i in base),initial_braces=[dict(id=e['id'],state=e['brace_state'],force_n=e['axial_force_n']) for e in eq['members'] if e['brace_state']],peak_translation_m=r['peak_incremental_translation_m'],maximum_energy_defect_j=r['maximum_energy_defect_j'],recovered_energy_difference_j=r['maximum_recovered_energy_difference_j'],slack_force_n=r['maximum_slack_force_n'],minimum_brace_force_n=r['minimum_brace_force_n'],endpoint_switches=r['final']['brace_switches'],switching_steps=r['final']['switching_steps'],accepted_substeps=r['final']['substeps'],maximum_internal_switch_step_s=r['final']['maximum_switch_step_s'],completed_ticks=r['completed_ticks'],diagnostic=r['diagnostic'])


def read(root):
    root=Path(root);report=json.loads((root/'summary.json').read_text());seal=report.pop('content_sha256');require(digest(encoded(report))==seal,'Summary seal mismatch')
    for name in report['cases']:read_record(root,name)
    report['content_sha256']=seal;return report


def run(binary,gravity,root,inertia="beam"):
    root=Path(root).resolve();root.mkdir(parents=True,exist_ok=False);ws=Workspace(root);native=binding(binary);gravity_binding=gravity_identity(gravity)
    scene,masses=model();scene=weighted(scene,masses,gravity)
    if inertia=="linear":
        from axial_brace_inertia import condense_rotations
        scene=condense_rotations(scene,masses)
    report=dict(schema='structural_sim_slack_brace_study_v1',cases={},native=native,gravity_native=gravity_binding,author_source_sha256=digest(Path(__file__).read_bytes()),brace_inertia=inertia,scope='Same physical frame, payload and complete gravity; '+inertia+' reference consistent brace mass. Endpoint switches are brackets, not certified event locations.')
    cases=[]
    for sign in (-1,0,1):
        s=copy.deepcopy(scene);lateral=excitation(s,5*sign)
        for j,node in enumerate(s['nodes']):
            if lateral[3*j]:s['loads'].append(dict(id='held-lateral-'+node['id'],target=node['id'],kind='nodal',components=[lateral[3*j],0,0,0,0,0],pressure_pa=0.))
        q=request(s,masses);q['factors']=[0.];cases.append((f'static-{sign:+d}',s,q))
    for dt in (.001,.0005,.00025):cases.append((f'vibration-{round(dt*1e6)}us',scene,request(scene,masses,dt,.32)))
    for name,s,q in cases:
        if inertia=="linear":q["brace_inertia"]="linear"
        r,code=execute(binary,s,q);require(code in (0,3),'Case refused '+name+': '+r.get('diagnostic',''))
        record=dict(scene_sha256=digest(encoded(s)),request_sha256=digest(encoded(q)),model_text=encoded(s).decode(),request_text=encoded(q).decode(),native=native,result=r);record['content_sha256']=digest(encoded(record));ws.publish(name+'-result.json',encoded(record));read_record(root,name)
        report['cases'][name]=summary(r);print(name,json.dumps(report['cases'][name]),flush=True)
    report['confidence']=assess({name:read_record(root,name) for name in report['cases']})
    report['content_sha256']=digest(encoded(report));ws.publish('summary.json',encoded(report));read(root);return report


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--native',type=Path);p.add_argument('--gravity-native',type=Path);p.add_argument('--workspace',required=True,type=Path);p.add_argument('--read',action='store_true');p.add_argument('--brace-inertia',choices=['beam','linear'],default='beam');a=p.parse_args()
    if a.read:print(json.dumps(read(a.workspace),indent=2))
    else:
        if a.native is None or a.gravity_native is None:p.error('Running requires both numerical binaries')
        run(a.native,a.gravity_native,a.workspace,a.brace_inertia)
