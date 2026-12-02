"""Independent elastic-rail and mount oracle for the static reference drawer."""
import argparse
from copy import deepcopy
import json
import math
from pathlib import Path
import tempfile

from test_mounting_assembly import solve_dense
from test_drawer_observation_bundle import cli, sha, write
from drawer.document import reference

N = 30  # Six drawer coordinates followed by six at each of four rail endpoints.


def energy(matrix, row, modulus):
    """Hessian of 1/2 modulus * (row dot displacement)^2."""
    for i,a in row.items():
        for j,b in row.items():
            matrix[i][j] += modulus*a*b


def cross(a,b):
    x,y,z = a
    u,v,w = b
    return [y*w-z*v,z*u-x*w,x*v-y*u]


def oracle(study,config,payloads,rail_weight):
    geom,cab = study['geometry'],study['cabinet']
    material,section = cab['material'],cab['section']
    length,spacing = geom['mount_span_m'],geom['slide_spacing_m']
    accel = study['acceleration_m_s2']
    matrix = [[0.]*N for _ in range(N)]
    rhs = [0.]*N
    nodes = {}
    for payload in payloads:
        f = [payload['mass_kg']*g for g in accel]
        for i,v in enumerate(f+cross(payload['com_m'],f)):
            rhs[i] += v
    for side_index,side in enumerate(('left','right')):
        start = 6+12*side_index
        for end in range(2):
            base = start+6*end
            x = end*length-config['extension_m']
            y = (side_index-.5)*spacing
            nodes['ground_'+side+str(end)] = (base,[x,y,0.])
            for i,k in enumerate(cab['mount_stiffness']):
                matrix[base+i][base+i] += k
            # Rigid drawer displacement at the slide minus rail-end translation.
            linear = [{0:1,5:-y},{1:1,5:x},{2:1,3:y,4:-x}]
            for i,row in enumerate(linear):
                row[base+i] = -1
                energy(matrix,row,config['slide_stiffness_n_per_m'][side][i])
        E = material['youngs_modulus_pa']
        energy(matrix,{start:-1,start+6:1},E*section['area_m2']/length)
        energy(matrix,{start+3:-1,start+9:1},material['shear_modulus_pa']*section['torsion_j_m4']/length)
        # Two-point Gauss integration of cubic Hermite curvature energy and
        # uniform gravity virtual work. Both integrals are exact for these rails.
        for t in ((1-1/math.sqrt(3))/2,(1+1/math.sqrt(3))/2):
            weight = length/2
            line_mass = material['density_kg_m3']*section['area_m2'] if rail_weight else 0.
            rhs[start] += weight*line_mass*accel[0]*(1-t)
            rhs[start+6] += weight*line_mass*accel[0]*t
            for axis,rotation,sign,inertia in ((1,5,1,'iz_m4'),(2,4,-1,'iy_m4')):
                indices = (start+axis,start+rotation,start+6+axis,start+6+rotation)
                curvature = ((12*t-6)/length**2,sign*(6*t-4)/length,
                             (6-12*t)/length**2,sign*(6*t-2)/length)
                energy(matrix,dict(zip(indices,curvature)),weight*E*section[inertia])
                shape = (1-3*t*t+2*t**3,sign*length*(t-2*t*t+t**3),
                         3*t*t-2*t**3,sign*length*(t**3-t*t))
                for i,h in zip(indices,shape):
                    rhs[i] += weight*line_mass*accel[axis]*h
    displacement = solve_dense(matrix,rhs)
    wrench = {node:[-k*displacement[base+i] for i,k in enumerate(cab['mount_stiffness'])]
              for node,(base,_) in nodes.items()}
    return wrench,{node:r for node,(_,r) in nodes.items()}


def equilibrium(study,config):
    geom,cab = study['geometry'],study['cabinet']
    length = geom['mount_span_m']
    rail_mass = cab['material']['density_kg_m3']*cab['section']['area_m2']*length
    masses = [(p['mass_kg'],p['com_m']) for p in [study['drawer'],*study['contents']]]
    for sign in (-1,1):
        masses.append((rail_mass,[length/2-config['extension_m'],sign*geom['slide_spacing_m']/2,0]))
    resultant = [0.]*6
    for mass,arm in masses:
        f = [mass*g for g in study['acceleration_m_s2']]
        for i,v in enumerate(f+cross(arm,f)):
            resultant[i] -= v
    return resultant


def compare(expected,actual,arms):
    assert expected.keys()==actual.keys()==arms.keys()
    def totals(rows):
        net = [0.]*6
        for node,w in rows.items():
            transport = cross(arms[node],w[:3])
            for i in range(3):
                net[i] += w[i]
                net[i+3] += w[i+3]+transport[i]
        return net
    assert all(len(w)==6 and all(math.isfinite(x) for x in w) for rows in (actual,expected) for w in rows.values())
    errors = {n:[a-b for a,b in zip(actual[n],w)] for n,w in expected.items()}
    return dict(expected=expected,actual=actual,errors=errors,resultant=totals(actual),
                failed_nodes=[n for n,v in errors.items() if max(map(abs,v))>1e-7],
                resultant_error=[a-b for a,b in zip(totals(actual),totals(expected))])


def exercise(root,binary):
    study = reference()
    study['acceleration_m_s2']=[1,-2,-9.80665]
    study['contents'].append(dict(study['contents'][0],id='tools',mass_kg=7,com_m=[-.08,.12,.04]))
    for c in study['configurations']:
        c['slide_stiffness_n_per_m']=dict(left=[1e6,.8e6,2e6],right=[.3e6,.7e6,.4e6])
    source=root/'base.json'
    write(source,study)
    for c in study['configurations']:
        for pid,frame,values,axes in (
            ('contents','pack',[.1,-.2,0],[[0,1,0],[-1,0,0],[0,0,1]]),
            ('tools','toolbox',[.04,-.08,.12],[[0,0,1],[1,0,0],[0,1,0]])):
            observation=dict(schema='drawer_com_observation_v1',study_sha256=sha(source),payload=pid,
                             configuration=c['id'],components_frame=frame,components_m=values,
                             source_frame=dict(id=frame,axes_in_world=axes))
            write(root/'observation.json',observation)
            new=root/(c['id']+'-'+pid+'.json')
            cli('author','--from-study',source,'--payload',pid,'--observation',root/'observation.json','--output',new)
            source=new
    bundle=root/'healthy'
    cli('run',source,'--binary',binary,'--output',bundle)
    pair=cli('compare-loads',bundle,'--payloads','contents','tools','--binary',binary)
    assert pair['status']=='agrees'
    swapped=deepcopy(study)
    for c in swapped['configurations']:
        k=c['slide_stiffness_n_per_m']
        k['left'],k['right']=k['right'],k['left']
    write(root/'swapped.json',swapped)
    cli('run',root/'swapped.json','--binary',binary,'--output',root/'swapped')
    report={}
    for c in study['configurations']:
        name=c['id']
        full,arms=oracle(study,c,[study['drawer'],*study['contents']],True)
        def support_rows(folder):
            native=json.loads((folder/'cases'/name/'native_result.json').read_bytes())
            return {n['id']:n['reaction'] for n in native['nodes'] if n['id'] in arms}
        healthy=compare(full,support_rows(bundle),arms)
        fault=compare(full,support_rows(root/'swapped'),arms)
        partitions={}
        for key,payloads in [('first',study['contents'][:1]),('second',study['contents'][1:]),('combined',study['contents'])]:
            predicted,_=oracle(study,c,payloads,False)
            measured={n:v[key] for n,v in pair['configurations'][name]['supports'].items()}
            partitions[key]=compare(predicted,measured,arms)
        balance=equilibrium(study,c)
        for case in (healthy,fault):
            assert max(abs(a-b) for a,b in zip(case['resultant'],balance))<1e-7
        report[name]=dict(expected_equilibrium=balance,full=healthy,payloads=partitions,swapped=fault)
        assert not healthy['failed_nodes'] and all(not v['failed_nodes'] for v in partitions.values())
        assert len(fault['failed_nodes'])==4 and max(map(abs,fault['resultant_error']))<1e-7
    write(root/'elastic.json',report)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--binary',type=Path,required=True)
    p.add_argument('--evidence',type=Path)
    args=p.parse_args()
    if args.evidence:
        args.evidence.mkdir(exist_ok=False)
        exercise(args.evidence,args.binary)
    else:
        with tempfile.TemporaryDirectory() as folder:
            exercise(Path(folder),args.binary)
    print('PASS: absolute elastic support reactions, individual and combined payloads, balanced left/right stiffness swap')
