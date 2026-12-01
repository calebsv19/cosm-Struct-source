"""Explicit mass/load attribution. Downward imposed loads never count as weight."""
import copy,math
import numpy as np
from .frame import inventory

def assess(scene,masses,native_mass,ledger,limits):
    sources=inventory(scene,masses);total=sum(sources.values());mass_error=abs(total-native_mass)/max(total,1e-20)
    base=dict(inventory_mass_kg=total,native_mass_kg=native_mass,relative_inventory_difference=mass_error)
    if ledger is None:return dict(base,status='unknown',reason='Gravity attribution absent; total downward load cannot establish weight coverage')
    g=np.asarray(ledger['gravity_m_s2'],dtype=float)
    if g.shape!=(3,) or not np.all(np.isfinite(g)) or np.linalg.norm(g[:2])==0 or g[2]!=0:raise ValueError('Finite nonzero planar gravity vector required')
    nodes={n['id']:n for n in scene['nodes']};loads={l['id']:l for l in scene['loads']};parts={k:np.zeros(3) for k in loads};weights={};moments={};invalid=[]
    centers={}
    for e in scene['members']:
        a,b=nodes[e['node_a']],nodes[e['node_b']];centers['member:'+e['id']]=((a['x_m']+b['x_m'])/2,(a['y_m']+b['y_m'])/2)
    for mass in masses:
        n=nodes[mass['node']];centers['payload:'+mass['id']]=(n['x_m'],n['y_m'])
    for kind in ('weight_allocations','imposed_allocations'):
        for allocation in ledger[kind]:
            load_id=allocation['load_id'];v=np.asarray(allocation['components'],dtype=float)
            if load_id not in loads or v.shape!=(3,) or not np.all(np.isfinite(v)):raise ValueError('Invalid load allocation')
            parts[load_id]+=v
            if kind=='weight_allocations':
                source=allocation['source']
                if source not in sources:raise ValueError('Unknown mass source '+source)
                weights[source]=weights.get(source,np.zeros(3))+v;n=nodes[loads[load_id]['target']];moments[source]=moments.get(source,0.)+n['x_m']*v[1]-n['y_m']*v[0]+v[2]
    reconstruction=max((float(np.max(abs(parts[k]-np.asarray(v['components'][:3])))) for k,v in loads.items()),default=0.)
    covered=[]
    for source,value in weights.items():
        expected=sources[source]*g;x,y=centers[source];moment=x*expected[1]-y*expected[0]
        if np.linalg.norm(value-expected)>1e-8*max(1,np.linalg.norm(expected)) or abs(moments[source]-moment)>1e-8*max(1,abs(moment)):invalid.append(source)
        else:covered.append(source)
    missing=[k for k in sources if k not in covered];missing_mass=sum(sources[k] for k in missing);weight=sum(weights.values(),np.zeros(3));imposed=sum((np.asarray(a['components']) for a in ledger['imposed_allocations']),np.zeros(3));consistent=mass_error<=limits['mass_relative'] and reconstruction<1e-8 and not invalid
    return dict(base,status=('complete' if not missing else 'missing_gravity') if consistent else 'inconsistent_attribution',gravity_m_s2=g.tolist(),expected_weight_n=(total*g).tolist(),attributed_weight_n=weight.tolist(),imposed_load_n=imposed.tolist(),load_reconstruction_error=reconstruction,covered_mass_kg=sum(sources[k] for k in covered),missing_mass_kg=missing_mass,missing_weight_n=(missing_mass*g).tolist(),missing_sources=missing,incorrect_weight_sources=invalid,scope='Coverage proves declared source weight force AND moment accounting only. It does not validate distributed-load shape, physical density, damping or capacity.')

def complete_nodal_control(scene,masses,ledger):
    """Separate verification fixture, never an automatic repair of baseline loads.
    Equal endpoint weights preserve each member's weight resultant and moment;
    no claim of exact distributed beam load fields is made.
    """
    scene=copy.deepcopy(scene);ledger=copy.deepcopy(ledger);sources=inventory(scene,masses);g=ledger['gravity_m_s2']
    for e in scene['members']:
        source='member:'+e['id']
        for end in ('a','b'):
            load_id='weight-'+e['id']+'-'+end;v=[.5*sources[source]*x for x in g]
            scene['loads'].append(dict(id=load_id,target=e['node_'+end],kind='nodal',components=v+[0.,0.,0.],pressure_pa=0.))
            ledger['weight_allocations'].append(dict(source=source,load_id=load_id,components=v))
    return scene,ledger
