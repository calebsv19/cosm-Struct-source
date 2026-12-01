"""SS1.5–7 real CLI against independent joint/load/section closed forms."""
import argparse
import copy
from decimal import Decimal, localcontext
import hashlib
import json
import math
from pathlib import Path
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--binary', type=Path, required=True)
    args = parser.parse_args()
    binary = args.binary.resolve()
    root = Path(__file__).resolve().parents[1]
    seed = json.loads((root/'examples/cantilever_nodal.json').read_text())
    with localcontext() as ctx:
        ctx.prec = 60
        E, L, P, Q = map(Decimal, ['200e9', '2', '1000', '1000'])
        A = Decimal('.1')*Decimal('.2')
        I = Decimal('.1')*Decimal('.2')**3/12
        EI, EA = E*I, E*A
        tip = float(-P*L**3/(3*EI))
        udl_tip = float(-Q*L**4/(8*EI))
        udl_rotation = float(-Q*L**3/(6*EI))
        span_sag = float(5*Q*L**4/(384*EI))
        fixed_sag = float(Q*L**4/(384*EI))
        cant_energy = float(Q**2*L**5/(40*EI))
        fixed_energy = float(Q**2*L**5/(1440*EI))
        stress = float(P*L*Decimal('.1')/I)
        span_stress = float(Q*L**2/8*Decimal('.1')/I)
    comparisons = 0
    report = []
    def close(actual, expected, floor=1e-10):
        nonlocal comparisons
        comparisons += 1
        assert math.isfinite(actual) and abs(actual-expected) <= floor+abs(expected)*1e-6, (actual, expected)
    def by(result, field, id):
        return next(x for x in result[field] if x['id'] == id)
    def beam(result):
        return by(result, 'members', 'beam')
    def joint_model(ky=1e7, kr=1e6):
        m = copy.deepcopy(seed)
        m['nodes'].append({'id':'ground', 'x_m':0, 'y_m':0})
        m['supports'][0]['node'] = 'ground'
        m['connections'] = [{'id':'joint','node_a':'ground','node_b':'a','kind':'elastic','dof_mask':7,
                              'stiffness':[1e8,ky,kr,0,0,0]}]
        return m
    def uniform():
        m = copy.deepcopy(seed)
        m['loads'] = [{'id':'line','target':'beam','kind':'uniform_local','components':[0,-1000,0,0,0,0],'pressure_pa':0}]
        return m
    with tempfile.TemporaryDirectory(prefix='structural-response-') as name:
        directory = Path(name)
        def run(label, model, status='ok', code=0, raw=None):
            path = directory/'model.json'
            data = raw if raw is not None else json.dumps(model).encode()
            path.write_bytes(data)
            proc = subprocess.run([str(binary),'--input-root',str(directory),'solve-static',str(path)],capture_output=True,text=True,timeout=10)
            assert proc.returncode == code, (label, proc.returncode, proc.stdout, proc.stderr)
            assert path.read_bytes() == data
            result = json.loads(proc.stdout if code == 0 else proc.stderr)
            assert result['status'] == status, (label, result)
            report.append({'case':label,'status':status,'input_sha256':hashlib.sha256(data).hexdigest()})
            if code:
                assert not proc.stdout
                return result
            assert result['checkpoint'] == 'SS1'
            assert result['solver_profile'] == 'frame_linear_uniform_v1'
            d = result['diagnostics']
            assert d['geometric_rank'] == d['free_coordinates'] and d['relative_residual'] <= 1e-10
            close(d['external_work_j'],2*d['strain_energy_j'],1e-12)
            close(d['member_strain_energy_j']+d['connection_strain_energy_j'],d['strain_energy_j'],1e-12)
            # Recovered end resisting forces equal section cuts with opposite A/B signs.
            for member in result['members']:
                n = member['axial_force_coefficients_n'];v = member['shear_force_coefficients_n'];mm = member['bending_moment_coefficients_nm']
                expected = [-n[0],v[0],-mm[0],sum(n),-sum(v),sum(mm)]
                for a,b in zip(member['end_forces'], expected): close(a,b,1e-7)
            return result

        m = joint_model();m['connections'][0]['force_limits'] = [0,500,1000]
        r = run('elastic_root_combined',m)
        close(by(r,'nodes','b')['uy_m'],tip-.0001-.004)
        close(by(r,'nodes','a')['rz_rad'],-.002)
        j = by(r,'connections','joint')
        close(j['force_on_a'][1],-1000,1e-7);close(j['force_on_a'][2],-2000,1e-7)
        close(j['utilization'][1],2);close(j['utilization'][2],2)
        assert j['force_assessed'] and j['limits_exceeded'] and j['force_limit_mask'] == 6
        close(r['diagnostics']['connection_strain_energy_j'],2.05,1e-12)
        close(beam(r)['max_tension_pa'],stress,1e-2)
        # Exact translations plus a finite rotational spring; no penalty translations.
        m = joint_model();m['connections'][0].update(dof_mask=4,stiffness=[0,0,1e6,0,0,0])
        m['connections'].append({'id':'pin','node_a':'ground','node_b':'a','kind':'pinned','dof_mask':3,'stiffness':[0]*6})
        r = run('exact_pin_rotational_spring',m);close(by(r,'nodes','b')['uy_m'],tip-.004)
        assert not by(r,'connections','pin')['force_assessed']
        for kr in [1e4,1e8,1e10]:
            m['connections'][0]['stiffness'][2] = kr
            r = run('rotational_limit_'+str(kr),m);close(by(r,'nodes','b')['uy_m'],tip-4000/kr)
        m = joint_model();m['loads'][0]['components'] = [1000,0,0,0,0,0]
        r = run('axial_spring',m);close(by(r,'nodes','b')['ux_m'],float(P*L/EA)+1e-5)
        close(by(r,'connections','joint')['force_on_a'][0],1000,1e-7)
        m = joint_model();second = copy.deepcopy(m['connections'][0]);second['id'] = 'parallel';m['connections'].append(second)
        r = run('parallel_springs',m);close(by(r,'nodes','b')['uy_m'],tip-.00005-.002)
        close(by(r,'connections','joint')['force_on_a'][1],-500,1e-7)
        m = joint_model();m['nodes'].append({'id':'mid_joint','x_m':0,'y_m':0})
        m['connections'][0]['node_b'] = 'mid_joint';second = copy.deepcopy(m['connections'][0]);second.update(id='series',node_a='mid_joint',node_b='a');m['connections'].append(second)
        r = run('series_springs',m);close(by(r,'nodes','b')['uy_m'],tip-.0002-.008)
        m = joint_model();m['connections'].append({'id':'exact','node_a':'ground','node_b':'a','kind':'rigid','dof_mask':7,'stiffness':[0]*6})
        r = run('spring_parallel_exact_tie',m);close(by(r,'nodes','b')['uy_m'],tip)
        assert by(r,'connections','joint')['force_on_a'] == [0,0,0]
        m = joint_model(1e20,1e20);r = run('extreme_stiff_root_rigid_limit',m)
        close(by(r,'nodes','b')['uy_m'],tip)
        m = joint_model(1e-6,1e-6);run('extreme_soft_joint_conditioning',m,'ill_conditioned',4)
        m = joint_model();m['connections'][0]['stiffness'][2] = 0;run('zero_active_stiffness',m,'invalid_model',2)
        m = joint_model();m['nodes'][-1]['x_m'] = .1;run('elastic_offset',m,'unsupported',3)
        m = joint_model();m['connections'][0].update(dof_mask=4,stiffness=[0,0,1e6,0,0,0]);run('missing_joint_translation',m,'underconstrained',4)
        for limits in [[-1,0,0],[0,1e309,0],[0,1], 'wrong']:
            m = joint_model();m['connections'][0]['force_limits'] = limits;run('invalid_force_limit_'+str(limits),m,'invalid_model',2)
        m = joint_model();m['connections'][0].update(dof_mask=4,stiffness=[0,0,1e6,0,0,0],force_limits=[1,0,0]);run('inactive_force_limit',m,'invalid_model',2)

        r = run('cantilever_uniform',uniform());close(by(r,'nodes','b')['uy_m'],udl_tip)
        close(by(r,'nodes','b')['rz_rad'],udl_rotation);close(by(r,'supports','anchor')['fy_n'],2000,1e-7)
        close(by(r,'supports','anchor')['mz_nm'],2000,1e-7);close(beam(r)['max_tension_pa'],stress,1e-2)
        close(beam(r)['max_shear_pa'],150000,1e-2);close(r['diagnostics']['strain_energy_j'],cant_energy,1e-12)
        # Independent extremum of q*x*(L^3-2L*x^2+x^3)/(24EI) relative to cantilever chord.
        x = 2*(1-4**(-1/3))
        v = -1000*x*x*(6*4-4*2*x+x*x)/(24*float(EI))
        close(beam(r)['deflection_location_m'],x)
        close(beam(r)['max_chord_deflection_m'],abs(v-udl_tip*x/2))
        m = uniform();m['members'][0]['release_b'] = True
        r = run('uniform_released_tip',m);close(by(r,'nodes','b')['uy_m'],udl_tip)
        assert by(r,'nodes','b')['rz_rad'] == 0
        close(beam(r)['end_rotations_rad'][1],udl_rotation);close(beam(r)['end_forces'][5],0,1e-7)
        m = uniform();m['members'][0].update(release_a=True,release_b=True,deflection_limit_m=span_sag/2)
        m['supports'] = [{'id':'left','node':'a','dof_mask':3},{'id':'right','node':'b','dof_mask':2}]
        r = run('simply_supported_uniform_two_releases',m)
        close(beam(r)['max_chord_deflection_m'],span_sag);close(beam(r)['deflection_location_m'],1)
        close(beam(r)['max_tension_pa'],span_stress,1e-2);close(beam(r)['deflection_utilization'],2)
        close(by(r,'supports','left')['fy_n'],1000,1e-7);close(by(r,'supports','right')['fy_n'],1000,1e-7)
        assert beam(r)['limits_exceeded'] and r['diagnostics']['limits_exceeded']
        assert by(r,'nodes','a')['uy_m'] == by(r,'nodes','b')['uy_m'] == 0
        m['members'][0].update(release_a=False,release_b=False,deflection_limit_m=0)
        r = run('simply_supported_no_releases',m);close(beam(r)['max_chord_deflection_m'],span_sag)
        m = uniform();m['supports'].append({'id':'right','node':'b','dof_mask':7})
        r = run('fixed_fixed_uniform',m);close(beam(r)['max_chord_deflection_m'],fixed_sag)
        close(abs(beam(r)['end_forces'][2]),1000*4/12,1e-7)
        close(r['diagnostics']['strain_energy_j'],fixed_energy,1e-12)
        assert r['diagnostics']['algebraic_strain_energy_j'] == 0 and r['diagnostics']['strain_energy_j'] > 0
        m = uniform();m['members'][0]['release_b'] = True;m['supports'].append({'id':'right','node':'b','dof_mask':2})
        r = run('fixed_pinned_uniform',m);close(by(r,'supports','anchor')['fy_n'],1250,1e-7)
        close(by(r,'supports','right')['fy_n'],750,1e-7);close(by(r,'supports','anchor')['mz_nm'],500,1e-7)
        m['members'][0].update(release_a=True,release_b=False)
        m['supports'] = [{'id':'left','node':'a','dof_mask':3},{'id':'right','node':'b','dof_mask':7}]
        r = run('pinned_fixed_uniform',m);close(by(r,'supports','right')['fy_n'],1250,1e-7)
        close(by(r,'supports','left')['fy_n'],750,1e-7);close(by(r,'supports','right')['mz_nm'],-500,1e-7)
        m = uniform();m['loads'][0]['components'] = [1000,0,0,0,0,0]
        r = run('axial_uniform',m);close(by(r,'nodes','b')['ux_m'],float(Q*L**2/(2*EA)))
        close(beam(r)['max_tension_pa'],100000,1e-2)
        m = copy.deepcopy(seed);m['loads'] = [];m['gravity_m_s2'] = [0,-9.80665,0]
        r = run('gravity_only',m);ratio = 600*.02*9.80665/1000
        close(by(r,'nodes','b')['uy_m'],udl_tip*ratio);close(by(r,'supports','anchor')['fy_n'],2000*ratio,1e-7)
        m = uniform();m['gravity_m_s2'] = [0,-9.80665,0];m['loads'].append(copy.deepcopy(seed['loads'][0]))
        r = run('gravity_uniform_nodal_superposition',m);close(by(r,'nodes','b')['uy_m'],tip+udl_tip*(1+ratio))
        close(by(r,'supports','anchor')['fy_n'],3000+2000*ratio,1e-7)
        m = uniform();m['loads'][0]['kind'] = 'uniform_global';m['members'][0].update(node_a='b',node_b='a')
        r = run('uniform_endpoint_reversed',m);close(by(r,'nodes','b')['uy_m'],udl_tip)
        close(beam(r)['max_tension_pa'],stress,1e-2)
        for kind in ['uniform_local','uniform_global']:
            m = uniform();angle = math.radians(37);co,si = math.cos(angle),math.sin(angle)
            m['nodes'][0].update(x_m=10,y_m=-4);m['nodes'][1].update(x_m=10+2*co,y_m=-4+2*si)
            m['loads'][0]['kind'] = kind
            if kind == 'uniform_global':m['loads'][0]['components'] = [1000*si,-1000*co,0,0,0,0]
            r = run('rotated_'+kind,m);close(by(r,'nodes','b')['ux_m'],-udl_tip*si);close(by(r,'nodes','b')['uy_m'],udl_tip*co)
            close(beam(r)['max_tension_pa'],stress,1e-2)
        m = uniform();m['nodes'].append({'id':'mid','x_m':1,'y_m':0})
        m['members'][0]['node_b'] = 'mid';other = copy.deepcopy(m['members'][0]);other.update(id='second',node_a='mid',node_b='b');m['members'].append(other)
        other = copy.deepcopy(m['loads'][0]);other.update(id='second_line',target='second');m['loads'].append(other)
        r = run('uniform_mesh_split',m);close(by(r,'nodes','b')['uy_m'],udl_tip)
        close(r['diagnostics']['strain_energy_j'],cant_energy,1e-12)
        close(beam(r)['max_tension_pa'],stress,1e-2)
        for sign in [-1,1]:
            m = copy.deepcopy(seed);m['loads'][0]['components'][0] = sign*100000
            mat = m['materials'][0];mat.update(allowable_tension_pa=7e6,allowable_compression_pa=7e6)
            r = run('combined_normal_'+str(sign),m)
            close(beam(r)['max_tension_pa'],8e6 if sign > 0 else 0,1e-2)
            close(beam(r)['max_compression_pa'],8e6 if sign < 0 else 0,1e-2)
            assert beam(r)['limits_exceeded']
        m = copy.deepcopy(seed);m['materials'][0]['allowable_shear_pa'] = 37500
        r = run('shear_limit_exceeded',m);close(beam(r)['shear_utilization'],2)
        assert beam(r)['limits_exceeded']
        # Numerical admission is separate from authored capacity; linearity persists above limits.
        m = uniform();m['loads'][0]['components'][1] *= 2
        r = run('double_uniform_load',m);close(by(r,'nodes','b')['uy_m'],2*udl_tip)
        close(beam(r)['max_tension_pa'],2*stress,1e-2);close(r['diagnostics']['strain_energy_j'],4*cant_energy,1e-12)
        m = uniform();m['loads'][0]['components'][1] = 0
        r = run('zero_uniform_load',m);assert beam(r)['max_chord_deflection_m'] == 0 and r['diagnostics']['strain_energy_j'] == 0
        m = uniform();m['loads'][0]['components'][1] = -1e308
        run('uniform_load_overflow',m,'numerical_failure',4)
        for label,change in [
            ('unknown_optional',lambda m:m['members'][0].update(unknown_limit=1)),
            ('negative_deflection_limit',lambda m:m['members'][0].update(deflection_limit_m=-1)),
            ('typed_deflection_limit',lambda m:m['members'][0].update(deflection_limit_m='bad')),
            ('line_target_node',lambda m:m['loads'][0].update(target='b')),
            ('line_moment',lambda m:m['loads'][0]['components'].__setitem__(2,1)),
            ('line_pressure',lambda m:m['loads'][0].update(pressure_pa=1)),
        ]:
            m = uniform();change(m);run(label,m,'invalid_model',2)
        m = uniform();raw = json.dumps(m).replace('"release_b": false','"release_b": false, "deflection_limit_m": 1, "deflection_limit_m": 2').encode()
        run('duplicate_optional_key',m,'invalid_model',2,raw)
        m = uniform();ordinary = run('canonical_result',m)
        for key in ['nodes','materials','sections','members','supports','connections','loads']:m[key].reverse()
        reordered = run('reordered_result',m)
        ordinary.pop('input_fingerprint_fnv1a64');reordered.pop('input_fingerprint_fnv1a64');assert ordinary == reordered
    print(json.dumps({'schema':'structural_sim_ss1_response_proof_v1','comparisons':comparisons,'cases':report},sort_keys=True))


if __name__ == '__main__':
    main()
