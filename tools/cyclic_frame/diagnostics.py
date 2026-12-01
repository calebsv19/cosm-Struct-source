"""Readable sampled histories and explicitly bounded confidence screens."""
from collections import defaultdict
from .document import validate

LIMITS = dict(relative_energy=1e-4, slack_force_n=1e-8, time_motion=.002, time_stress=.005)


def assess(scene, result, model=None, request=None):
    info = validate(scene)
    if 'samples' not in result:
        return dict(status='refused', diagnostic=result.get('diagnostic', 'Native admission refused'), confidence='unavailable')
    samples = result['samples']
    initial = samples[0]
    order = result['full_order']
    roof = [i for i, x in enumerate(order) if x['component'] == 0 and x['id'] in ('n20', 'n21', 'n22')]
    states = {m['id']: m['brace_state'] for m in initial['members'] if m['brace_state']}
    transitions = defaultdict(lambda: dict(slack_to_taut=0, taut_to_slack=0))
    brackets = []
    for event in result['switches']:
        changed = []
        for member in event['braces']:
            key, state = member['id'], member['state']
            before = states[key]
            if before != state:
                transitions[key]['slack_to_taut' if before == 1 else 'taut_to_slack'] += 1
                changed.append(dict(member=key, before=before, after=state))
            states[key] = state
        brackets.append(dict(start_s=event['bracket_start_s'], end_s=event['bracket_end_s'], changes=changed,
                             internal_endpoint_changes=event['endpoint_changes']))
    parents = defaultdict(lambda: dict(slack_to_taut=0, taut_to_slack=0))
    for key, counts in transitions.items():
        parent = key.rsplit('-e', 1)[0]
        for direction, count in counts.items():
            parents[parent][direction] += count
    repeated = sorted({key.rsplit('-e', 1)[0] for key, counts in transitions.items() if min(counts.values()) >= 2})
    rows = []
    for sample in samples:
        rows.append(dict(time_s=sample['time_s'], roof_increment_m=sum(sample['total_u'][i]-result['equilibrium_u'][i] for i in roof)/len(roof),
                         slack_segments=sum(m['brace_state'] == 1 for m in sample['members']),
                         kinetic_energy_j=sample['kinetic_energy_j'], strain_energy_j=sample['strain_energy_j'],
                         damping_work_j=sample['damping_work_j'], energy_defect_j=sample['energy_defect_j'],
                         zero_tangent_directions=sample['tangent_zero_directions']))
    held = [g-c for g, c in zip(result['equilibrium_internal'], result['equilibrium_constraint'])]
    scale = max([1e-8] + [abs(s['strain_energy_j']-result['held_energy_j']-
                sum(f*(u-u0) for f,u,u0 in zip(held,s['total_u'],result['equilibrium_u'])))+
                s['kinetic_energy_j'] for s in samples])
    relative = result['maximum_energy_defect_j'] / scale
    final = result['final']
    complete = result['status'] == 'completed' and result['completed_ticks'] == info['steps']
    energy_ok = relative <= LIMITS['relative_energy']
    unilateral_ok = result['maximum_slack_force_n'] <= LIMITS['slack_force_n'] and result['minimum_brace_force_n'] >= -LIMITS['slack_force_n']
    gravity = None
    if model is not None and request is not None:
        from confidence.frame import inventory
        mass = sum(inventory(model, request['masses']).values())
        load = -sum(x['components'][1] for x in model['loads'])
        base = sum(x for d, x in zip(order, result['equilibrium_constraint']) if d['component'] == 1 and d['id'] in ('n00','n01','n02'))
        gravity = dict(mass_kg=mass, mass_error_kg=result['mass_kg']-mass,
                       weight_error_n=load-(mass*9.80665+6000.), base_balance_error_n=base-load)
        gravity['pass'] = abs(gravity['mass_error_kg']) < 1e-8 and abs(gravity['weight_error_n']) < 1e-6 and abs(gravity['base_balance_error_n']) < 1e-6
    # A completed trajectory and a successful switching experiment are different outcomes.
    confidence = 'run_checks_pass_convergence_unassessed' if complete and energy_ok and unilateral_ok and gravity and gravity['pass'] and len(repeated) >= 2 else 'needs_attention'
    return dict(status=result['status'], confidence=confidence, diagnostic=result['diagnostic'],
                completed_ticks=result['completed_ticks'], free_coordinates=result['free_coordinates'],
                limits=LIMITS, relative_energy_defect=relative, energy_scale_j=scale,
                energy_check=energy_ok, unilateral_check=unilateral_ok, gravity=gravity,
                repeatedly_switching_parents=repeated, parent_transitions=dict(parents),
                internal_endpoint_switches=final['brace_switches'], switch_brackets=brackets,
                maximum_internal_switch_step_s=final['maximum_switch_step_s'],
                maximum_zero_tangent_directions=final['maximum_tangent_zero_directions'],
                mechanism_substeps=final['mechanism_substeps'], samples=rows,
                integrator=scene.get('integrator','newmark'),
                accuracy_controls=scene.get('accuracy',dict(time_tolerance_scale=1.,maximum_substep_s=0.,maximum_trials=1023)),
                internal_accuracy=final.get('accuracy'),
                peak_increment_m=result['peak_incremental_translation_m'],
                beam_column_stress_envelope=result.get('section_envelope'),
                switch_scope='Public-tick brackets and net endpoint states; internal counts can include switches hidden within a tick. Not exact event times.',
                convergence='Not measured by one run; compare matched time grids and meshes separately.',
                physical_scope='Planar elastic frame, tension-only polygonal braces, fixed reference inertia. No compression buckling or collapse certificate.')


def compare(coarse, fine):
    """Matched stored-time field comparison; rejects different physical experiments."""
    from ss4.contracts import require
    import copy
    a, b = copy.deepcopy(coarse['experiment']), copy.deepcopy(fine['experiment'])
    ratio = a['dynamics']['dt_s']/b['dynamics']['dt_s']
    aa=a.pop('accuracy',dict(time_tolerance_scale=1.,maximum_substep_s=0.,maximum_trials=1023))
    bb=b.pop('accuracy',dict(time_tolerance_scale=1.,maximum_substep_s=0.,maximum_trials=1023))
    aa.setdefault('maximum_bisections',12);bb.setdefault('maximum_bisections',12)
    ia=a.pop('integrator','newmark');ib=b.pop('integrator','newmark')
    if ia != ib:
        require(ratio==1, 'Method comparison requires identical public forcing grids')
        kind='method_comparison'
    elif ratio == 1:
        ac=aa['maximum_substep_s'] or a['dynamics']['dt_s'];bc=bb['maximum_substep_s'] or b['dynamics']['dt_s']
        require(bb['time_tolerance_scale']<=aa['time_tolerance_scale'] and bc<=ac and bb['maximum_bisections']>=aa['maximum_bisections'] and
                (bb['time_tolerance_scale']<aa['time_tolerance_scale'] or bc<ac or bb['maximum_bisections']>aa['maximum_bisections']), 'Require tighter internal accuracy controls')
        kind='internal_accuracy'
    else:
        require(ratio >= 2 and abs(ratio-round(ratio)) < 1e-9 and aa==bb, 'Require integer public time refinement with identical internal controls')
        kind='public_time_step'
    a['dynamics'].pop('dt_s'); b['dynamics'].pop('dt_s')
    require(a == b, 'Time comparison requires the same physical recipe and mesh')
    require(coarse['model_text'] == fine['model_text'], 'Compiled physical models differ')
    x, y = coarse['result'], fine['result']
    require(x['status'] == y['status'] == 'completed', 'Stopped histories are not convergence evidence')
    require(x['completed_ticks'] == validate(coarse['experiment'])['steps'] and
            y['completed_ticks'] == validate(fine['experiment'])['steps'], 'Incomplete histories are not convergence evidence')
    require(x['full_order'] == y['full_order'], 'Coordinate order differs')
    require(len(x['samples']) == len(y['samples']), 'Saved time grids differ')
    peak = delta = host_peak = host_delta = 0.
    governing_motion = governing_host = None
    for sx, sy in zip(x['samples'], y['samples']):
        require(abs(sx['time_s']-sy['time_s']) < 1e-10, 'Saved physical times differ')
        for i, item in enumerate(y['full_order']):
            if item['component'] >= 2:
                continue
            ux = sx['total_u'][i]-x['equilibrium_u'][i]
            uy = sy['total_u'][i]-y['equilibrium_u'][i]
            location = dict(id=item['id'], component=item['component'], time_s=sy['time_s'], difference_m=abs(ux-uy))
            if abs(ux-uy) > delta:
                governing_motion = location
            peak, delta = max(peak, abs(uy)), max(delta, abs(ux-uy))
            if '-p' not in item['id']:
                if abs(ux-uy) > host_delta:
                    governing_host = location
                host_peak, host_delta = max(host_peak, abs(uy)), max(host_delta, abs(ux-uy))
    motion = delta / max(peak, 1e-12)
    host_motion = host_delta / max(host_peak, 1e-12)
    stress = abs(x['peak_member_end_stress_pa']-y['peak_member_end_stress_pa']) / max(y['peak_member_end_stress_pa'], 1.)
    def beam_peak(result):
        return max(m['maximum_stress_pa'] for m in result['section_envelope']['members'] if not m['axial_only'])
    beam_stress = abs(beam_peak(x)-beam_peak(y))/max(beam_peak(y), 1.)
    native_match = coarse.get('native') == fine.get('native') if 'native' in coarse and 'native' in fine else None
    passed = motion <= LIMITS['time_motion'] and host_motion <= LIMITS['time_motion'] and stress <= LIMITS['time_stress'] and beam_stress <= LIMITS['time_stress']
    return dict(confidence=('within_selected_method_difference_limits' if kind=='method_comparison' else ('within_selected_differences_native_changed' if native_match is False else 'within_selected_time_limits')) if passed else 'needs_attention', limits=LIMITS, comparison_kind=kind, integrators=[ia,ib], same_native_artifact=native_match,
                motion_relative=motion, host_motion_relative=host_motion, member_end_stress_relative=stress,
                governing_motion=governing_motion, governing_host_motion=governing_host,
                beam_column_peak_stress_relative=beam_stress,
                motion_pass=motion <= LIMITS['time_motion'], stress_pass=stress <= LIMITS['time_stress'],
                host_motion_pass=host_motion <= LIMITS['time_motion'], beam_column_stress_pass=beam_stress <= LIMITS['time_stress'],
                internal_endpoint_switch_counts=[x['final']['brace_switches'], y['final']['brace_switches']],
                scope='Matched saved-time translations, non-brace-interior host/attachment motion and public-tick member-end/beam-column section peak envelopes; switch counts reported independently, not required identical.')
