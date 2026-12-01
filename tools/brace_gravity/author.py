import copy,json,math,subprocess,tempfile
from pathlib import Path
from confidence.frame import model as baseline,gravity_ledger
from braced_frame_assembly import encoded
from ss4.contracts import digest,decode,require

PROFILES=(5,7,9,10) # Other12 physical members retain5 elements each.

def mesh(upper):
    if upper not in PROFILES:raise ValueError('Selected upper-brace counts are5,7,9,10')
    scene,masses=baseline(1);nodes={n['id']:n for n in scene['nodes']};members=[]
    for e in scene['members']:
        parent=e['id'].rsplit('-e',1)[0];count=upper if parent in ('brace-2-0','brace-2-1') else 5;a,b=nodes[e['node_a']],nodes[e['node_b']];chain=[a['id']]
        for j in range(1,count):
            name=f'{parent}-n{j}';scene['nodes'].append(dict(id=name,x_m=a['x_m']+(b['x_m']-a['x_m'])*j/count,y_m=a['y_m']+(b['y_m']-a['y_m'])*j/count));chain.append(name)
        chain.append(b['id'])
        for j in range(count):members.append(dict(e,id=f'{parent}-e{j+1}',node_a=chain[j],node_b=chain[j+1]))
    scene['members']=members;return scene,masses

def identity(binary):
    binary=Path(binary).resolve();p=binary.parent.parent/'member_gravity_identity.json';r=decode(p.read_bytes());require(digest(binary.read_bytes())==r['binary_sha256'],'Gravity compiler binary changed');require(all(digest(Path(k).read_bytes())==v for k,v in r['inputs'].items()),'Gravity compiler source changed');return dict(binary_sha256=r['binary_sha256'],input_manifest_sha256=digest(p.read_bytes()))

def project(binary,scene):
    with tempfile.TemporaryDirectory(prefix='structural-weight-') as root:
        p=Path(root)/'model.json';p.write_bytes(encoded(scene));run=subprocess.run([str(Path(binary).resolve()),str(p)],capture_output=True,text=True)
    require(run.returncode==0,'Gravity projection refused: '+run.stdout+run.stderr);r=json.loads(run.stdout);require(r['status']=='completed','Gravity projection incomplete');return r

def apply(scene,masses,projection):
    scene=copy.deepcopy(scene);ledger=gravity_ledger(scene,masses);nodes={n['id']:n for n in scene['nodes']};elements={m['id']:m for m in scene['members']};compiled={e['id']:e['local_equivalent_gravity'] for e in projection['members']};world={};totals={n['id']:[0.,0.,0.] for n in scene['nodes']}
    require(set(compiled)==set(elements),'Gravity projection topology changed')
    for name,e in elements.items():
        a,b=nodes[e['node_a']],nodes[e['node_b']];L=math.hypot(b['x_m']-a['x_m'],b['y_m']-a['y_m']);c=(b['x_m']-a['x_m'])/L;s=(b['y_m']-a['y_m'])/L;local=compiled[name];forces=[]
        for j,end in enumerate(('a','b')):
            x,y,moment=local[3*j:3*j+3];v=[c*x-s*y,s*x+c*y,moment];load='member-g-'+name+'-'+end;scene['loads'].append(dict(id=load,target=e['node_'+end],kind='nodal',components=v+[0.,0.,0.],pressure_pa=0.));ledger['weight_allocations'].append(dict(source='member:'+name,load_id=load,components=v));totals[e['node_'+end]]=[a+b for a,b in zip(totals[e['node_'+end]],v)];forces+=v
        world[name]=forces
    error=max(abs(totals[d['id']][d['component']]-v) for d,v in zip(projection['full_order'],projection['force']));require(error<1e-8,'Per-element and full shared gravity compilation disagree')
    return scene,ledger,dict(member_world_equivalent=world,gravity_m_s2=projection['gravity_m_s2'],projection_scatter_error=error,law='Shared reference-Hermite consistent dead gravity; member weight only, attached payload already authored; reference mass and fixed-global loads.')

def check_model(scene,masses,projection):
    """Reconstruct entire derived document; never silently strip changed loads."""
    # Strip only generated loads, then reproduce their values from shared output.
    base=copy.deepcopy(scene);base['loads']=[l for l in scene['loads'] if not l['id'].startswith('member-g-')]
    expected,ledger,metadata=apply(base,masses,projection)
    require(expected==scene,'Authored member gravity differs from its source projection');return base,ledger,metadata
