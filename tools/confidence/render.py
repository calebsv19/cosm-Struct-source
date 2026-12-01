"""Human interpretation generated from the sealed diagnostics, not hand graded."""
def pct(value):return 'undefined' if value is None else f'{100*value:.4g}%'

def markdown(r):
    lines=['# Braced-frame automatic confidence diagnostics','',
      'Selected soft-braced loaded elastic frame, 200kg payload and67.5kN pulse. '
      'This is a discrete numerical confidence assessment with explicit physical-load attribution.','',
      '| Check | Result |','| --- | --- |']
    lines += [f'| {k.replace("_"," ")} | {v.replace("_"," ")} |' for k,v in r['summary'].items()]
    lines+=['','## Mesh comparisons','',
      '| Elements per physical member | Motion difference | Roof mean difference | Worst parent stress difference | Worst joint moment difference | Result |',
      '| --- | ---: | ---: | ---: | ---: | --- |']
    for k,v in r['mesh'].items():lines.append(f'| {k} | {pct(v["translation_relative_difference"])} | {pct(v["roof_mean_relative_difference"])} | {pct(v["maximum_member_stress_relative_difference"])} | {pct(v["maximum_joint_moment_relative_difference"])} | {v["status"]} |')
    last=r['mesh']['4-to-5'];parent=max(last['member_end_stress_relative_differences'],key=lambda k:last['member_end_stress_relative_differences'][k] or 0)
    lines+=['',f'Governing local stress-history comparison: **{parent}**, {pct(last["member_end_stress_relative_differences"][parent])}. Each parent is normalized by its own finer sampled peak; global motion and local fields are graded separately.',
      '', '## Time-step comparisons','', '| Coarse to fine, seconds | Motion difference | Worst parent stress difference | Result |','| --- | ---: | ---: | --- |']
    for k,v in r['time_step'].items():lines.append(f'| {k} | {pct(v["translation_relative_difference"])} | {pct(v["maximum_member_stress_relative_difference"])} | {v["status"]} |')
    lines+=['','## Modes','', 'Maximum-sum one-to-one mass-weighted shape assignment uses the finer native mass matrix after reference-Hermite projection. First12 modes are monitored with a16-mode bank. Close modes use subspace assurance; their individual identities remain ambiguous. Unreported modes are not renormalized.','',
      '| Mesh comparison | Result | Worst monitored frequency difference | Bank free-lateral mass fraction |','| --- | --- | ---: | ---: |']
    for k,v in r['mode_tracking'].items():lines.append(f'| {k} | {v["status"]} | {pct(max(p["frequency_relative_difference"] for p in v["pairs"] if p["fine_rank"]<=12))} | {pct(v["reported_free_lateral_mass_fraction"])} |')
    lines+=['','## Energy and gravity','', 'Energy checks independently grade defect relative to incremental motion-energy scale, monotonic damping, recovered field-energy closure and projected force/moment balance. A small energy defect does not certify spatial resolution.','',f'Energy time-refinement defects [J]: {r["energy_time_refinement"]["defects_j"]}; ratios: {r["energy_time_refinement"]["coarse_to_fine_ratios"]}.']
    g=r['gravity']['m4'];control=r['gravity']['explicit_nodal_weight_control']
    lines+=['',f'Mass inventory {g["inventory_mass_kg"]:.6f}kg; native mass {g["native_mass_kg"]:.6f}kg. Expected total weight {abs(g["expected_weight_n"][1]):.3f}N; attributed payload weight {abs(g["attributed_weight_n"][1]):.3f}N; separate imposed load {abs(g["imposed_load_n"][1]):.3f}N. Missing member mass {g["missing_mass_kg"]:.6f}kg and weight {abs(g["missing_weight_n"][1]):.3f}N. Baseline status: **{g["status"]}**.',
      '',f'Separate explicit endpoint-weight control: **{control["status"]}**. This verifies force/moment bookkeeping and native admission; it is not an automatic baseline repair or exact distributed beam-load qualification.',
      '', '## Limits and next boundary','',f'Six-element probe: {r["capacity_probe"]}. The256-free-coordinate limit is preserved; no failed solve is counted as convergence.']
    lines+=['']+['- '+s for s in r['limitations']]
    lines+=['','Next: resolve the flagged local field through targeted refinement/capacity work and author member gravity before strengthening physical-result claims. Chosen tolerances and exact source/input identities are in confidence-report.json. JSON/report readback is solver-free.','']
    return '\n'.join(lines)
