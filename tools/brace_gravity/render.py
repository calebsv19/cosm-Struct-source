"""Readable assessment derived only from the sealed report."""
def pct(value):
    return 'undefined' if value is None else f'{100*value:.4g}%'

def markdown(r):
    lines=['# Upper-brace refinement and complete member gravity','',
      'The final selected mesh, time-step, modes, energy and gravity checks '+
      ('pass.' if all(r['summary'][k]=='within_tolerances' for k in ('mesh','time_step','modes','energy')) and r['summary']['gravity']=='complete' else 'require attention; see the individual results below.'),'',
      'Other 12 physical members retain 5 elements. Both upper braces vary through 5, 7, 9 and 10 elements. Shared-core reference-consistent gravity includes equivalent forces and bending couples; payload weight and the independent 6000 N floor load remain. Both native end and gravity-enhanced section stress are graded.','',
      '| Upper-brace mesh comparison | Motion | Native end stress | Gravity-enhanced section stress | Joint moment | Result |',
      '| --- | ---: | ---: | ---: | ---: | --- |']
    for key,value in r['mesh'].items():
        raw,enhanced=value['native_constitutive_end'],value['gravity_enhanced_section']
        lines.append(f'| {key} | {pct(raw["translation_relative_difference"])} | {pct(raw["maximum_member_stress_relative_difference"])} | {pct(enhanced["maximum_member_stress_relative_difference"])} | {pct(raw["maximum_joint_moment_relative_difference"])} | {value["status"]} |')
    lines+=['','## Time, modes, energy and gravity','']
    for key,value in r['time_step'].items():
        lines.append(f'- Time step {key} s: motion {pct(value["native_constitutive_end"]["translation_relative_difference"])}, enhanced stress {pct(value["gravity_enhanced_section"]["maximum_member_stress_relative_difference"])}, {value["status"]}.')
    for key,value in r['mode_tracking'].items():
        difference=max(p['frequency_relative_difference'] for p in value['pairs'] if p['fine_rank']<=12)
        lines.append(f'- Modes {key}: {value["status"]}; worst monitored frequency difference {pct(difference)}.')
    lines.append(f'- Energy: {r["summary"]["energy"]}; defects in joules {r["energy_refinement"]["defects_j"]}, refinement ratios {r["energy_refinement"]["coarse_to_fine_ratios"]}.')
    g=r['gravity']['10']
    lines += [f'- Gravity: {g["status"]}; mass {g["inventory_mass_kg"]:.6f} kg, attributed weight {abs(g["attributed_weight_n"][1]):.3f} N, imposed load {abs(g["imposed_load_n"][1]):.3f} N, missing weight {abs(g["missing_weight_n"][1]):.3g} N.',
      f'- Finest free coordinates: {r["free_coordinates"]["10"]}/256; no capacity increase.',
      f'- Gravity particular-solution stress bound: {r["recovery"]["maximum_gravity_bubble_stress_bound_pa"]:.3f} Pa. Raw native forces, energies and stress histories remain separately available.','', '## Scope','']
    lines += ['- '+s for s in r['limitations']]
    return '\n'.join(lines)+'\n'
