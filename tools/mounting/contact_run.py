"""Bind native spatial compliance, core contact history and reconstructed equilibria."""
from copy import deepcopy
import math
from pathlib import Path
import shutil
import subprocess
import tempfile
from .document import compile_model
from .layers import stiffnesses
from .contact_geometry import add_pair, preload, relative, scaled
from .report import summarize, markdown
from ss4.bundle import publish_bundle
from ss4.contracts import decode, digest, encode, require
from ss4.native import NativeSession, identity


def companion_identity(binary):
    binary=Path(binary).resolve(strict=True);p=binary.parent.parent/'contact_identity.json'
    d=decode(p.read_bytes());require(digest(binary.read_bytes())==d['binary_sha256'],'Contact binary identity mismatch','identity_mismatch')
    for name,h in d['inputs'].items():require(digest(Path(name).read_bytes())==h,'Contact source identity mismatch','identity_mismatch')
    return d


def run_contact(case,binary,contact_binary,output):
    case=Path(case).resolve();original=case.read_bytes();d=decode(original);model=compile_model(d)
    groups=[g for g in d['compliant_interfaces'] if g['layer']['normal_behavior']=='compression_only']
    interfaces={v['id']:v for v in d['interfaces']};connections={j['id']:j for j in d['model']['connections']}
    joints={key:connections[v['connection_id']] for key,v in interfaces.items()}
    output=Path(output).absolute();require(not output.exists() and output.parent.is_dir(),'Output must be fresh with an existing parent','conflict')
    cid=companion_identity(contact_binary);stage=Path(tempfile.mkdtemp(prefix='.contact-',dir=output.parent))
    try:
        probe=stage/'probe.json'
        with NativeSession(binary,stage) as native:
            def solve(m):
                probe.write_bytes(encode(m));return native.solve(probe)
            n=3*len(groups);zero=scaled(model,0);zero['loads']=[];baseline=solve(zero)
            def all_q(raw):return [x for g in groups for x in relative(joints[g['interface_id']],raw)]
            offset=all_q(baseline);require(max(abs(x) for x in offset)<1e-12,'Unforced open base is not stationary','invalid_result')
            compliance=[[0.]*n for _ in range(n)]
            for col in range(n):
                m=deepcopy(zero);f=[0.,0.,0.];f[col%3]=-1
                add_pair(m,joints[groups[col//3]['interface_id']],f,'probe_force')
                q=all_q(solve(m))
                for row in range(n):compliance[row][col]=q[row]-offset[row]
            steps=d['contact_history']['steps'];free=[];loaded=[]
            for step in steps:
                m=scaled(model,step['load_factor']);preload(m,groups,joints,step['preload_factor'])
                free.append(all_q(solve(m)));loaded.append(m)
            request=dict(count=len(groups),compliance=[x for row in compliance for x in row],
                         normal_stiffness=[stiffnesses(g)[0][0] for g in groups],
                         shear_stiffness=[stiffnesses(g)[0][1] for g in groups],
                         gap_m=[g['layer'].get('initial_gap_m',0) for g in groups],
                         friction=[g['layer'].get('friction_coefficient',0) for g in groups],
                         free_relative_steps=free,maximum_iterations=d['contact_history']['maximum_iterations'])
            tension=[[p for p in g['bypasses'] if p.get('normal_behavior')=='tension_only'] for g in groups]
            request['tension_bypass_stiffness']=[[p['stiffness_n_per_m'][0] for p in row] for row in tension]
            request['tension_bypass_rest_shift_m']=[[p.get('normal_rest_shift_m',0) for p in row] for row in tension]
            request['preload_factors']=[s['preload_factor'] for s in steps]
            (stage/'contact_request.json').write_bytes(encode(request))
            p=subprocess.run([str(Path(contact_binary).resolve()),str(stage/'contact_request.json')],capture_output=True,timeout=120)
            require(p.returncode==0,'Core contact history refused: '+p.stdout.decode(errors='replace')[:1000],'nonconvergence')
            core=decode(p.stdout,32*1024*1024);require(len(core['steps'])==len(steps),'Contact step count mismatch','invalid_result')
            history=[];reconstructions=[];last_raw=None;last_result=None
            for index,(step,state,m) in enumerate(zip(steps,core['steps'],loaded)):
                m=deepcopy(m)
                for i,g in enumerate(groups):add_pair(m,joints[g['interface_id']],state['traction_on_a_local'][3*i:3*i+3],'contact_'+str(i))
                raw=solve(m);reconstructions.append(m);recovered=all_q(raw)
                mismatch=max(abs(a-b) for a,b in zip(recovered,state['relative_m']))
                require(mismatch<=1e-10+1e-8*max(abs(x) for x in recovered),'Contact reconstruction disagrees with core state','invalid_result')
                augmented=deepcopy(raw);raw_joints={j['id']:j for j in raw['connections']};contacts=[];energy_correction=0
                for i,g in enumerate(groups):
                    q=recovered[3*i:3*i+3];f=state['pad_traction_on_a_local'][3*i:3*i+3];paths=[];total=list(f)
                    for path in g['bypasses']:
                        pid='bypass_'+g['id']+'_'+path['id'];j=raw_joints[pid];pf=list(j['force_on_a_local']);shift=path.get('normal_rest_shift_m',0)*step['preload_factor']
                        pf[0]-=path['stiffness_n_per_m'][0]*shift
                        stretch=q[0]-shift
                        if path.get('normal_behavior')=='tension_only':pf[0]=max(0,pf[0]);stretch=max(0,stretch)
                        energy_correction+=.5*path['stiffness_n_per_m'][0]*(stretch**2-q[0]**2)
                        total=[a+b for a,b in zip(total,pf[:3])]
                        paths.append(dict(id=pid,force_on_a_local=pf,normal_rest_shift_m=shift,basis=path['basis'],stiffness_n_per_m=path['stiffness_n_per_m'],
                            normal_behavior=path.get('normal_behavior','bilateral_linear'),normal_state='slack' if path.get('normal_behavior')=='tension_only' and pf[0]<=1e-7 else 'engaged'))
                    augmented['connections'].append(dict(id=interfaces[g['interface_id']]['connection_id'],force_on_a_local=total+[0,0,0],relative_displacement=q+[0,0,0],force_assessed=True))
                    compression=max(0,-(q[0]+g['layer'].get('initial_gap_m',0)));kt=request['shear_stiffness'][i]
                    strain=max(compression/g['layer']['thickness_m'],math.hypot(f[1],f[2])/kt/g['layer']['thickness_m'])
                    mode='open' if state['mode'][i]==0 else ('closed_frictionless' if g['layer'].get('friction_coefficient',0)==0 else ['open','stick','slip'][state['mode'][i]])
                    contacts.append(dict(interface=g['interface_id'],mode=mode,
                        contact_load_state='touching' if abs(q[0]+g['layer'].get('initial_gap_m',0))<=1e-12 and abs(f[0])<=1e-7 else ('open' if q[0]+g['layer'].get('initial_gap_m',0)>1e-12 else 'compressed'),
                        opening_m=max(0,q[0]+g['layer'].get('initial_gap_m',0)),compression_m=compression,
                        relative_m=q,traction_on_a_local=f,normal_compression_n=max(0,-f[0]),
                        friction_limit_n=g['layer'].get('friction_coefficient',0)*max(0,-f[0]),
                        slip_m=state['slip_m'][i],bypasses=paths,elastic_layer_strain=strain,
                        area_m2=g['layer']['area_m2'],thickness_m=g['layer']['thickness_m'],basis=g['layer']['basis'],
                        average_pressure_pa=max(0,-f[0])/g['layer']['area_m2'],average_shear_stress_pa=[x/g['layer']['area_m2'] for x in f[1:]],
                        normal_law_residual_n=f[0]-request['normal_stiffness'][i]*min(0,q[0]+g['layer'].get('initial_gap_m',0)),
                        friction_cone_excess_n=max(0,math.hypot(f[1],f[2])-g['layer'].get('friction_coefficient',0)*max(0,-f[0])),
                        linear_strain_screen='within_authored_range' if strain<=g['layer']['maximum_abs_strain'] else 'outside_authored_range'))
                    limit=1e-7+1e-8*max(1,math.hypot(*f))
                    require(abs(contacts[-1]['normal_law_residual_n'])<=limit and contacts[-1]['friction_cone_excess_n']<=limit,
                            'Reconstructed contact law/cone check failed','invalid_result')
                surrogate=deepcopy(d);surrogate['compliant_interfaces']=[g for g in d['compliant_interfaces'] if g not in groups]
                summary=summarize(surrogate,m,augmented)
                summary['schema']='structural_sim_mounting_contact_history_v1';summary['scope']='Quasi-static condensed native spatial base plus shared compression/Coulomb history; no impact, large geometry, bolt torque conversion, wear or capacity qualification'
                summary['contacts']=contacts;summary['step']=step;summary['core_residual_n']=state['residual_n'];summary['reconstruction_error_m']=mismatch
                summary['physical_spring_energy_j']=raw['strain_energy_j']+energy_correction+state['normal_energy_j']+state['shear_energy_j']
                require(math.isfinite(summary['physical_spring_energy_j']) and summary['physical_spring_energy_j']>=-1e-9,
                        'Reconstructed physical spring energy invalid','invalid_result')
                summary['algorithmic_dissipation_increment_j']=state['dissipation_increment_j'];summary['algorithmic_accumulated_dissipation_j']=state['accumulated_dissipation_j']
                summary['energy_scope']='Physical linear spring energy includes bolt rest shift and contact springs; Coulomb plastic work uses each increment end state, not a certified global work balance across opening/variable normal load'
                history.append(summary);last_raw=raw;last_result=summary
            nid=native.identity
        require(native.p.returncode==0 and identity(binary)==nid,'Spatial identity/exit changed during contact run','identity_mismatch')
        require(companion_identity(contact_binary)==cid,'Contact identity changed during run','identity_mismatch')
        last_result=deepcopy(last_result);last_result['history']=history
        last_result['identity']=dict(assembly_sha256=digest(original),model_sha256=digest(encode(model)),native=nid,
            native_result_sha256=digest(encode(last_raw)),contact_binary_sha256=cid['binary_sha256'],
            adapter_inputs={str(p.resolve()):digest(p.read_bytes()) for p in [*sorted(Path(__file__).parent.glob('*.py')),Path(__file__).parent.parent/'mounting_assembly.py']})
        for name,value in [('model.json',model),('native_result.json',last_raw),('result.json',last_result),('contact_history.json',core),('reconstruction_models.json',reconstructions)]:
            (stage/name).write_bytes(encode(value))
        (stage/'assembly.json').write_bytes(original);probe.unlink()
        text=markdown(last_result)+'\n## Contact history\n\n| Step | Interface | State | Compression N | Opening mm | Slip mm (Y,Z) |\n|---|---|---|---:|---:|---|\n'
        for h in history:
            for c in h['contacts']:text+='| %s | %s | %s | %.6g | %.6g | %s |\n'%(h['step']['id'],c['interface'],c['mode'],c['normal_compression_n'],c['opening_m']*1000,[x*1000 for x in c['slip_m']])
        text+='\n'+last_result['energy_scope']+'\n\nPreload is declared bolt shortening, not a torque or hardware clamp-rating prediction. Open contact carries no normal or tangential traction; the open-base must remain stable. See result.json for every accepted step.\n'
        (stage/'REPORT.md').write_text(text);files={p.name:digest(p.read_bytes()) for p in stage.iterdir() if p.is_file()}
        (stage/'manifest.json').write_bytes(encode(dict(schema='structural_sim_mounting_contact_bundle_v1',files=files)))
        require(not output.exists(),'Output appeared during contact solve','conflict');publish_bundle(stage, output);return last_result
    finally:
        if stage.exists():shutil.rmtree(stage)
