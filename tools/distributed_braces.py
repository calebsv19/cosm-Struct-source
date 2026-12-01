#!/usr/bin/env python3
"""Pin-jointed distributed braces: authoring and sealed local reference/frame runs."""
import argparse,copy,json,math
from pathlib import Path
from slack_braces import model,request,binding,summary,read
from axial_brace_inertia import condense_rotations
from nonlinear_braced_assembly import execute
from loaded_braced_assembly import read_record,excitation
from confidence.frame import inventory
from braced_frame_assembly import encoded
from ss4.contracts import digest,require
from ss4.storage import Workspace


def subdivide(scene,count):
    """Straight material geometry; no imposed sag or invented stiffness/mass."""
    require(isinstance(count,int) and 1<=count<=64,'Brace count must be 1..64; native compiled profile enforces capacity')
    require(not any(l['id'].startswith('member-g-brace-') for l in scene['loads']),'Refine before brace gravity allocation')
    scene=copy.deepcopy(scene);nodes={n['id']:n for n in scene['nodes']};members=[]
    for e in scene['members']:
        if not e['id'].startswith('brace-'):members.append(e);continue
        parent=e['id'].rsplit('-e',1)[0];a,b=nodes[e['node_a']],nodes[e['node_b']];chain=[a['id']]
        require(not any(l['target']==e['id'] for l in scene['loads']),'Refine before loading')
        for j in range(1,count):
            name=f'{parent}-p{j}';require(name not in nodes,'Brace node collision')
            scene['nodes'].append(dict(id=name,x_m=a['x_m']+(b['x_m']-a['x_m'])*j/count,y_m=a['y_m']+(b['y_m']-a['y_m'])*j/count));chain.append(name)
            # Axial segments carry no rotation or moment. This exact algebraic
            # coordinate constraint does not constrain either physical translation.
            scene['supports'].append(dict(id=name+'-algebraic-rz',node=name,dof_mask=4))
        chain.append(b['id'])
        members.extend(dict(e,id=f'{parent}-e{j+1}',node_a=chain[j],node_b=chain[j+1]) for j in range(count))
    scene['members']=members;return scene


def frame(count=2,beam_segments=5):
    scene,masses=model(beam_segments);scene=condense_rotations(scene,masses);scene=subdivide(scene,count)
    return scene,masses


def gravity(scene,masses,beam_baseline):
    """Reuse exact accepted frame weight allocations; replace only brace weights."""
    scene=copy.deepcopy(scene)
    scene['loads']+=copy.deepcopy([l for l in beam_baseline['loads'] if l['id'].startswith(('member-g-','payload-g-')) and not l['id'].startswith('member-g-brace-')])
    weights=inventory(scene,masses)
    for e in scene['members']:
        if not e['id'].startswith('brace-'):continue
        for end in ('a','b'):
            scene['loads'].append(dict(id='member-g-'+e['id']+'-'+end,target=e['node_'+end],kind='nodal',components=[0,-weights['member:'+e['id']]*9.80665/2,0,0,0,0],pressure_pa=0.))
    return scene


def reference(load=10.,gap=0.):
    base=Path(__file__).resolve().parents[1]
    s=json.loads((base/'examples/cantilever_nodal.json').read_text());s['gravity_m_s2']=[0,0,0];s['connections']=[]
    s['materials'][0].update(youngs_modulus_pa=2e7,density_kg_m3=600.)
    s['sections'][0].update(width_m=.1,height_m=.2)
    s['nodes']=[dict(id='a',x_m=-1.,y_m=0.),dict(id='c',x_m=0.,y_m=0.),dict(id='b',x_m=1.,y_m=0.)]
    e=s['members'][0];s['members']=[dict(e,id='brace-ref-e1',node_a='a',node_b='c'),dict(e,id='brace-ref-e2',node_a='c',node_b='b')]
    s['supports']=[dict(id='left',node='a',dof_mask=7),dict(id='right',node='b',dof_mask=7),dict(id='algebraic-rz',node='c',dof_mask=4)]
    s['loads']=[] if not load else [dict(id='weight',kind='nodal',target='c',components=[0,-load,0,0,0,0],pressure_pa=0.)]
    q=request(s,[],.00025,.1,gap=gap);q.update(brace_geometry='distributed',brace_inertia='linear',excitation=[0,0,0,0,-1,0,0,0,0]);return s,q


def run(binary,baseline,root,cycles=False):
    root=Path(root).resolve();root.mkdir(parents=True,exist_ok=False);ws=Workspace(root);native=binding(binary)
    accepted=json.loads(read_record(baseline,'static-+0')['model_text']) if not cycles else None;cases=[]
    ws.publish('contract.json',encoded(dict(schema='distributed_brace_study_v1',frame_brace_segments=[] if cycles else [2,4,8,12],beam_column_segments=5,duration_s=.64 if cycles else .32,time_steps_s=[.0005,.00025],time_motion_limit=.002,relative_energy_limit=1e-4,static_residual_n=1e-7,scope='Discrete fixed-reference-mass planar tension-only polygonal chain; no cable continuum/capacity certificate.')))
    for name,load,gap in ([] if cycles else [('reference-sag',10.,0.),('reference-gap',10.,.001),('reference-mechanism',0.,.001)]):
        s,q=reference(load,gap);q['factors']=[1.]*q['steps'];cases.append((name,s,q))
    for dt in (.0005,.00025):
        s,_=reference(0.,.00001);q=request(s,[],dt,.64 if cycles else .32,gap=.00001);q.update(brace_geometry='distributed',brace_inertia='linear',excitation=[0,0,0,0,-20,0,0,0,0]);cases.append((f'reference-{"cycle" if cycles else "switch"}-{round(dt*1e6)}us',s,q))
    for count in (() if cycles else (2,4,8,12)):
        scene,masses=frame(count);scene=gravity(scene,masses,accepted)
        for sign in (-1,0,1):
            s=copy.deepcopy(scene);lateral=excitation(s,5*sign)
            for i,node in enumerate(s['nodes']):
                if lateral[3*i]:s['loads'].append(dict(id='held-lateral-'+node['id'],target=node['id'],kind='nodal',components=[lateral[3*i],0,0,0,0,0],pressure_pa=0.))
            q=request(s,masses);q.update(brace_geometry='distributed',brace_inertia='linear',section_gravity_m_s2=[0.,-9.80665],factors=[0.]);cases.append((f'static-{count}-{sign:+d}',s,q))
        for dt in (.0005,.00025):
            q=request(scene,masses,dt,.32);q.update(brace_geometry='distributed',brace_inertia='linear',section_gravity_m_s2=[0.,-9.80665]);cases.append((f'vibration-{count}-{round(dt*1e6)}us',scene,q))
    report=dict(schema='structural_distributed_brace_study_v1',native=native,author_source_sha256=digest(Path(__file__).read_bytes()),cases={})
    from concurrent.futures import ThreadPoolExecutor
    def solve(case):
        name,s,q=case;r,code=execute(binary,s,q);return name,s,q,r,code
    # Two independent native processes; publication stays serialized below.
    pool=ThreadPoolExecutor(max_workers=2)
    for name,s,q,r,code in pool.map(solve,cases):
        record=dict(scene_sha256=digest(encoded(s)),request_sha256=digest(encoded(q)),model_text=encoded(s).decode(),request_text=encoded(q).decode(),native=native,result=r);record['content_sha256']=digest(encoded(record));ws.publish(name+'-result.json',encoded(record));read_record(root,name)
        report['cases'][name]=dict(status=r['status'],diagnostic=r.get('diagnostic'),code=code,free_coordinates=r.get('free_coordinates'),peak_m=r.get('peak_incremental_translation_m'),energy_defect_j=r.get('maximum_energy_defect_j'))
        print(name,json.dumps(report['cases'][name]),flush=True)
    pool.shutdown()
    report['content_sha256']=digest(encoded(report));ws.publish('summary.json',encoded(report));return report

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--native',type=Path);p.add_argument('--baseline',type=Path);p.add_argument('--workspace',type=Path,required=True);p.add_argument('--read',action='store_true');p.add_argument('--reference-cycles',action='store_true');a=p.parse_args()
    if a.read:print(json.dumps(read(a.workspace),indent=2))
    else:run(a.native,a.baseline,a.workspace,a.reference_cycles)
