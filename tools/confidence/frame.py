"""Same physical soft-braced frame, independently chosen mesh only."""
import math
from braced_frame_connections import model as beam_model
from loaded_braced_assembly import model as original_model

def model(segments):
    if segments not in (1,2,4,5,6):raise ValueError('Selected meshes are1,2,4,5,6')
    scene=beam_model(1 if segments==5 else segments,True,'vertical','semi')
    # Existing author helper deliberately accepts1/2/4/6. Remesh its physical
    # one-element skeleton here without changing that retained helper/binding.
    if segments==5:
        nodes={n['id']:n for n in scene['nodes']};members=[]
        for e in scene['members']:
            parent=e['id'].rsplit('-e',1)[0];a,b=nodes[e['node_a']],nodes[e['node_b']];chain=[a['id']]
            for j in range(1,segments):
                name=f'{parent}-n{j}';scene['nodes'].append(dict(id=name,x_m=a['x_m']+(b['x_m']-a['x_m'])*j/segments,y_m=a['y_m']+(b['y_m']-a['y_m'])*j/segments));chain.append(name)
            chain.append(b['id'])
            for j in range(segments):members.append(dict(e,id=f'{parent}-e{j+1}',node_a=chain[j],node_b=chain[j+1]))
        scene['members']=members
    nodes={n['id']:n for n in scene['nodes']}
    for level in (1,2):
        for bay in (0,1):
            parent=f'brace-{level}-{bay}';first=next(m for m in scene['members'] if m['id']==parent+'-e1');last=next(m for m in scene['members'] if m['id']==parent+f'-e{segments}')
            a,b=nodes[first['node_a']],nodes[last['node_b']];L=math.hypot(b['x_m']-a['x_m'],b['y_m']-a['y_m'])
            for member,end in ((first,'a'),(last,'b')):
                old=member['node_'+end];leaf=parent+'-'+end;scene['nodes'].append(dict(nodes[old],id=leaf));member['node_'+end]=leaf
                scene['connections'].append(dict(id=leaf+'-elastic',node_a=old,node_b=leaf,kind='elastic',dof_mask=7,stiffness=[.1*200e9*.04*.06/L]*2+[.1*200e9*.04*.06**3/(12*L),0,0,0]))
    masses=[dict(id=f'payload-{l}-{b}',node=f'n{l}{b}',mass_kg=200/6,inertia_kg_m2=0) for l in (1,2) for b in range(3)]
    for load in scene['loads']:load['components'][1]-=200*9.80665/6
    if segments==4:assert (scene,masses)==original_model('soft',200,'vertical',True),'Physical baseline changed'
    return scene,masses

def inventory(scene,masses):
    nodes={n['id']:n for n in scene['nodes']};sections={s['id']:s for s in scene['sections']};materials={m['id']:m for m in scene['materials']};out={}
    for e in scene['members']:
        a,b=nodes[e['node_a']],nodes[e['node_b']];s=sections[e['section']];out['member:'+e['id']]=materials[e['material']]['density_kg_m3']*s['width_m']*s['height_m']*math.hypot(b['x_m']-a['x_m'],b['y_m']-a['y_m'])
    out.update({'payload:'+m['id']:m['mass_kg'] for m in masses});return out

def gravity_ledger(scene,masses):
    """Explicit baseline attribution, not inferred from total downward force."""
    by_node={m['node']:m for m in masses};allocations=[];imposed=[]
    for load in scene['loads']:
        mass=by_node[load['target']];weight=[0.,-mass['mass_kg']*9.80665,0.]
        allocations.append(dict(source='payload:'+mass['id'],load_id=load['id'],components=weight))
        imposed.append(dict(load_id=load['id'],components=[load['components'][j]-weight[j] for j in range(3)]))
    return dict(gravity_m_s2=[0.,-9.80665,0.],weight_allocations=allocations,imposed_allocations=imposed)
