"""Closed, editable recipe for the existing two-storey frame and smooth reversals."""
import math
from ss4.contracts import closed, require

SCHEMA = 'structural_sim_cyclic_frame_experiment_v1'


def validate(scene):
    closed(scene, ('schema', 'title', 'mesh', 'dynamics', 'forcing'), ('accuracy','integrator'))
    require(scene['schema'] == SCHEMA, 'Use a cyclic frame experiment')
    require(isinstance(scene['title'], str) and 0 < len(scene['title']) <= 160, 'Title needs 1..160 characters')
    if 'integrator' in scene:
        require(scene['integrator'] in ('newmark','dormand_prince5','dormand_prince5_events'), 'Unknown cyclic integrator')
    mesh, dyn, force = scene['mesh'], scene['dynamics'], scene['forcing']
    closed(mesh, ('brace_segments', 'beam_column_segments'))
    for key, lo, hi in [('brace_segments', 1, 64), ('beam_column_segments', 1, 10)]:
        require(type(mesh[key]) is int and lo <= mesh[key] <= hi, 'Invalid ' + key)
    closed(dyn, ('dt_s', 'duration_s', 'sample_interval_s'))
    closed(force, ('roof_force_n', 'period_s', 'cycles'))
    for obj in (dyn, force):
        require(all(type(v) in (int, float) and math.isfinite(v) for v in obj.values()), 'Finite numeric controls required')
    require(.000025 <= dyn['dt_s'] <= .002, 'Time step must be 25us..2ms')
    require(.1 <= dyn['duration_s'] <= 8, 'Duration must be 0.1..8 seconds')
    require(.001 <= dyn['sample_interval_s'] <= .1, 'Sample interval must be 1..100ms')
    require(0 < abs(force['roof_force_n']) <= 60000, 'Signed per-roof-node force must be nonzero and at most 60000N')
    require(.1 <= force['period_s'] <= 2, 'Period must be 0.1..2 seconds')
    require(type(force['cycles']) is int and 1 <= force['cycles'] <= 8, 'Cycles must be 1..8')
    dt = dyn['dt_s']
    if 'accuracy' in scene:
        accuracy = scene['accuracy']
        closed(accuracy, ('time_tolerance_scale','maximum_substep_s','maximum_trials'), ('maximum_bisections',))
        depth=accuracy.get('maximum_bisections',12)
        require(type(depth) is int and 12 <= depth <= (28 if scene.get('integrator','newmark')!='newmark' else 16), 'Bisection depth outside method bound: Newmark16, DP5 28')
        scale, ceiling, trials = (accuracy[k] for k in ('time_tolerance_scale','maximum_substep_s','maximum_trials'))
        require(type(scale) in (int,float) and math.isfinite(scale) and 1e-4 <= scale <= 1, 'Accuracy scale must tighten the legacy tolerance: 1e-4..1')
        require(type(ceiling) in (int,float) and math.isfinite(ceiling) and (ceiling == 0 or dt/(2**depth) <= ceiling <= dt), 'Internal step ceiling must be zero or public dt/2**depth..dt')
        require(type(trials) is int and 1023 <= trials <= 16383, 'Trial budget must be 1023..16383')
    def ticks(value):
        n = round(value / dt)
        require(n >= 1 and abs(n * dt - value) <= 1e-10, 'Controls must align to the time-step grid')
        return n
    steps, stride, period = ticks(dyn['duration_s']), ticks(dyn['sample_interval_s']), ticks(force['period_s'])
    active = period * force['cycles']
    require(steps <= 16000 and 1 + math.ceil(steps / stride) <= 201, 'Tick or saved-sample bound exceeded', 'capacity')
    require(period >= 100 and steps - active >= period, 'Need at least 100 ticks/cycle and one free-vibration period')
    return dict(schema='structural_sim_cyclic_frame_validation_v1', physical_time_advance=False,
                steps=steps, sample_every=stride, forced_ticks=active, free_ticks=steps-active,
                numerical_admission='Performed by the native held equilibrium and transient owner at run time')


def factors(scene):
    info = validate(scene)
    period = round(scene['forcing']['period_s'] / scene['dynamics']['dt_s'])
    # Integer cutoff avoids a residual force at the authored release boundary.
    return [math.sin(2 * math.pi * (j % period) / period) ** 3 if j < info['forced_ticks'] else 0.
            for j in range(1, info['steps'] + 1)]


def prepare(scene, gravity_native):
    from distributed_braces import frame
    from slack_braces import weighted, request
    info = validate(scene)
    model, masses = frame(scene['mesh']['brace_segments'], scene['mesh']['beam_column_segments'])
    model = weighted(model, masses, gravity_native)
    q = request(model, masses, scene['dynamics']['dt_s'], scene['dynamics']['duration_s'], scene['forcing']['roof_force_n']/300.)
    q.update(brace_geometry='distributed', brace_inertia='linear', section_gravity_m_s2=[0., -9.80665],
             factors=factors(scene), sample_every=info['sample_every'])
    if 'integrator' in scene:
        q['integrator']=scene['integrator']
    if 'accuracy' in scene:
        q['accuracy'] = dict(scene['accuracy'])
    return model, q
