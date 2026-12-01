"""Optional qualification tool; OpenSees is not a product/runtime dependency.

The reference uses OpenSees beam/zeroLength elements and uniform eleLoad. Refined
interior node displacements are executable oracle values. Section stress/energy
are derived from independent reference end forces by equilibrium/section laws.
"""
import argparse
import hashlib
import importlib.metadata
import json
import math
from pathlib import Path
import subprocess

try:
    import openseespymac as ops
except ImportError:
    import openseespy.opensees as ops


def reference(model, segments):
    ops.wipe();ops.model('basic','-ndm',2,'-ndf',3)
    nodes={n['id']:n for n in model['nodes']};tags={id:i+1 for i,id in enumerate(sorted(nodes))}
    for id,tag in tags.items():ops.node(tag,nodes[id]['x_m'],nodes[id]['y_m'])
    masks={id:0 for id in nodes};active_rot={id:False for id in nodes}
    for support in model['supports']:masks[support['node']] |= support['dof_mask']
    for member in model['members']:
        for end in ['a','b']:
            if not member['release_'+end]:active_rot[member['node_'+end]]=True
    for joint in model['connections']:
        if joint['kind']=='elastic' and joint['dof_mask']&4:
            active_rot[joint['node_a']]=active_rot[joint['node_b']]=True
    for _ in range(len(nodes)):
        for joint in model['connections']:
            if joint['kind']=='rigid' and joint['dof_mask']&4:
                active_rot[joint['node_a']]=active_rot[joint['node_b']]=active_rot[joint['node_a']] or active_rot[joint['node_b']]
    for id in nodes:
        mask=masks[id]
        # Only coordinates already inactive in our declared released-end model.
        ops.fix(tags[id],int(bool(mask&1)),int(bool(mask&2)),int(bool(mask&4) or not active_rot[id]))
    ops.geomTransf('Linear',1)
    materials={m['id']:m for m in model['materials']};sections={s['id']:s for s in model['sections']}
    member_tags={};member_nodes={};line_loads={};next_node=len(nodes)+1;next_element=1
    for member in sorted(model['members'],key=lambda m:m['id']):
        a,b=nodes[member['node_a']],nodes[member['node_b']]
        dx,dy=b['x_m']-a['x_m'],b['y_m']-a['y_m'];length=math.hypot(dx,dy);co,si=dx/length,dy/length
        mat,sec=materials[member['material']],sections[member['section']]
        area=sec['width_m']*sec['height_m'];inertia=sec['width_m']*sec['height_m']**3/12
        mass=mat['density_kg_m3']*area;gx,gy=mass*model['gravity_m_s2'][0],mass*model['gravity_m_s2'][1]
        qx,qy=co*gx+si*gy,-si*gx+co*gy
        for load in model['loads']:
            if load['target']!=member['id'] or load['kind'] not in ['uniform_local','uniform_global']:continue
            x,y=load['components'][:2]
            qx+=x if load['kind']=='uniform_local' else co*x+si*y
            qy+=y if load['kind']=='uniform_local' else -si*x+co*y
        line_loads[member['id']]=(qx,qy,length,area,inertia,mat['youngs_modulus_pa'],co,si)
        node_list=[tags[member['node_a']]]
        for i in range(1,segments):
            ops.node(next_node,a['x_m']+dx*i/segments,a['y_m']+dy*i/segments);node_list.append(next_node);next_node+=1
        node_list.append(tags[member['node_b']]);member_nodes[member['id']]=node_list
        elements=[]
        for i in range(segments):
            release=int(i==0 and member['release_a'])+2*int(i==segments-1 and member['release_b'])
            ops.element('elasticBeamColumn',next_element,node_list[i],node_list[i+1],area,mat['youngs_modulus_pa'],inertia,1,'-release',release)
            elements.append(next_element);next_element+=1
        member_tags[member['id']]=elements
    springs={};material_tag=1
    for joint in model['connections']:
        if joint['kind']=='elastic':
            mat_tags=[];directions=[]
            for i,direction in enumerate([1,2,6]):
                if joint['dof_mask']&(1<<i):
                    ops.uniaxialMaterial('Elastic',material_tag,joint['stiffness'][i]);mat_tags.append(material_tag);material_tag+=1;directions.append(direction)
            ops.element('zeroLength',next_element,tags[joint['node_a']],tags[joint['node_b']],'-mat',*mat_tags,'-dir',*directions)
            springs[joint['id']]=next_element;next_element+=1
        elif joint['kind'] in ['rigid','pinned']:
            ops.equalDOF(tags[joint['node_a']],tags[joint['node_b']],*[i+1 for i in range(3) if joint['dof_mask']&(1<<i)])
    ops.timeSeries('Linear',1);ops.pattern('Plain',1,1)
    for load in model['loads']:
        if load['kind']=='nodal':ops.load(tags[load['target']],*load['components'][:3])
    for id,elements in member_tags.items():
        qx,qy,*_=line_loads[id]
        if qx or qy:
            for element in elements:ops.eleLoad('-ele',element,'-type','-beamUniform',qy,qx)
    ops.constraints('Transformation');ops.numberer('RCM');ops.system('FullGeneral')
    ops.algorithm('Linear');ops.integrator('LoadControl',1);ops.analysis('Static')
    assert ops.analyze(1)==0
    ops.reactions()
    displacements={id:list(ops.nodeDisp(tag)) for id,tag in tags.items()}
    # OpenSees nodeReaction exposes each node's residual before exact MP transfer.
    # Sum tied coordinate residuals at the authored support, preserving its meaning.
    parent={(id,i):(id,i) for id in nodes for i in range(3)}
    def group(key):
        while parent[key]!=key:key=parent[key]
        return key
    for joint in model['connections']:
        if joint['kind'] not in ['rigid','pinned']:continue
        for i in range(3):
            if joint['dof_mask']&(1<<i):parent[group((joint['node_b'],i))]=group((joint['node_a'],i))
    reactions={}
    for support in model['supports']:
        reactions[support['id']]=[sum(ops.nodeReaction(tags[id],i+1) for id in nodes if group((id,i))==group((support['node'],i)))
            if support['dof_mask']&(1<<i) else 0 for i in range(3)]
    forces={};samples={};energy=0
    gauss=[(.5-.5*math.sqrt(3/5),5/18),(.5,4/9),(.5+.5*math.sqrt(3/5),5/18)]
    for id,elements in member_tags.items():
        qx,qy,length,area,inertia,E,co,si=line_loads[id];step=length/segments
        first=ops.eleResponse(elements[0],'localForce');last=ops.eleResponse(elements[-1],'localForce')
        forces[id]=list(first[:3])+list(last[3:])
        samples[id]=[]
        for i,element in enumerate(elements):
            f=ops.eleResponse(element,'localForce')
            for t,weight in gauss:
                x=t*step;n=-f[0]-qx*x;moment=-f[2]+f[1]*x+qy*x*x/2
                energy+=.5*step*weight*(n*n/(E*area)+moment*moment/(E*inertia))
            # Independent section cuts at refined segment origins.
            n,v,m=-f[0],f[1],-f[2]
            displacement=ops.nodeDisp(member_nodes[id][i]);ux=co*displacement[0]+si*displacement[1];uy=-si*displacement[0]+co*displacement[1]
            samples[id].append({'t':i/segments,'u_m':ux,'v_m':uy,'N_n':n,'V_n':v,'M_nm':m,
                'sigma_plus_pa':n/area+m/(inertia/(sections[next(v['section'] for v in model['members'] if v['id']==id)]['height_m']/2)),
                'sigma_minus_pa':n/area-m/(inertia/(sections[next(v['section'] for v in model['members'] if v['id']==id)]['height_m']/2))})
    joint_forces={}
    for joint in model['connections']:
        if joint['kind']!='elastic':continue
        f=ops.eleResponse(springs[joint['id']],'force');joint_forces[joint['id']]=[-x for x in f[:3]]
        relative=[b-a for a,b in zip(displacements[joint['node_a']],displacements[joint['node_b']])]
        energy+=.5*sum(x*y for x,y in zip(joint_forces[joint['id']],relative))
    return {'nodes':displacements,'supports':reactions,'member_end_forces':forces,'member_samples':samples,'joint_force_on_a':joint_forces,'strain_energy_j':energy}


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--binary',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();root=Path(__file__).resolve().parents[1];contract=json.loads((root/'tests/external_reference_contract.json').read_text())
    assert ops.version()==contract['runtime_version'],ops.version()
    comparisons=0;cases=[]
    def close(actual,expected,floor):
        nonlocal comparisons
        comparisons+=1
        assert math.isfinite(actual) and math.isfinite(expected) and abs(actual-expected)<=floor+1e-6*abs(expected),(actual,expected,floor)
    def poly(coeff,t):return sum(c*t**i for i,c in enumerate(coeff))
    for name in contract['cases']:
        path=root/'tests/fixtures/ss1_external'/f'{name}.json';model=json.loads(path.read_text());ref=reference(model,contract['segments_per_member'])
        result=subprocess.run([str(args.binary.resolve()),'--input-root',str(path.parent),'solve-static',str(path)],text=True,capture_output=True,check=True)
        own=json.loads(result.stdout)
        for node in own['nodes']:
            for i,key in enumerate(['ux_m','uy_m','rz_rad']):
                if node['active_dof_mask']&(1<<i):close(node[key],ref['nodes'][node['id']][i],1e-10)
        for support in own['supports']:
            for key,expected in zip(['fx_n','fy_n','mz_nm'],ref['supports'][support['id']]):close(support[key],expected,1e-7)
        for member in own['members']:
            id=member['id']
            for actual,expected in zip(member['end_forces'],ref['member_end_forces'][id]):close(actual,expected,1e-7)
            source=next(m for m in model['members'] if m['id']==id);sec=next(s for s in model['sections'] if s['id']==source['section'])
            area=sec['width_m']*sec['height_m'];modulus=sec['width_m']*sec['height_m']**2/6
            for sample in ref['member_samples'][id]:
                t=sample['t'];n=poly(member['axial_force_coefficients_n'],t);moment=poly(member['bending_moment_coefficients_nm'],t)
                close(poly(member['axial_displacement_coefficients_m'],t),sample['u_m'],1e-10)
                close(poly(member['transverse_displacement_coefficients_m'],t),sample['v_m'],1e-10)
                close(n,sample['N_n'],1e-7);close(poly(member['shear_force_coefficients_n'],t),sample['V_n'],1e-7);close(moment,sample['M_nm'],1e-7)
                close(n/area+moment/modulus,sample['sigma_plus_pa'],1e-2);close(n/area-moment/modulus,sample['sigma_minus_pa'],1e-2)
        for joint in own['connections']:
            if joint['id'] in ref['joint_force_on_a']:
                for actual,expected in zip(joint['force_on_a'],ref['joint_force_on_a'][joint['id']]):close(actual,expected,1e-7)
        close(own['diagnostics']['strain_energy_j'],ref['strain_energy_j'],1e-12)
        cases.append({'case':name,'input_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'reference':ref,'status':'passed'})
    report={'schema':'structural_sim_ss1_external_proof_v1','reference_version':ops.version(),'contract':contract,'comparisons':comparisons,'cases':cases}
    args.output.write_text(json.dumps(report,indent=2)+'\n');ops.wipe()
    print('OpenSees '+ops.version()+': '+str(len(cases))+' cases / '+str(comparisons)+' response and section-cut comparisons passed')


if __name__=='__main__':main()
