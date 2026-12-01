"""Saved dynamic confidence and scope, never a fatigue/capacity certificate."""
def markdown(r):
    lines=['# Held drawer vibration: '+r['id'],'','**Structural adequacy and service life: unassessed.**','',r['scope'],'',
           '| Position | Lowest frequencies Hz | Incremental point motion mm | Incremental base force N | Finest temporal screen |',
           '|---|---|---:|---:|---|']
    for c in r['configurations']:
        lines.append('| %s | %s | %.6g | %.6g | %s |' % (c['id'],', '.join('%.5g'%m['frequency_hz'] for m in c['modes'][:3]),
                     c['peaks']['maximum_sampled_incremental_relative_drawer_point_motion_m']*1000,
                     c['peaks']['maximum_sampled_incremental_base_force_n'],c['comparisons'][-1]['screen']))
    lines+=['','The motion above is incremental relative to the moving base and gravity equilibrium. Total elastic connection forces and base reactions include static load. Global Rayleigh damping forces are not allocated as individual screw or pad loads.','',
            '## Confidence diagnostics','']
    for c in r['configurations']:
        finest=c['comparisons'][-1];energy=c['integrity'][-1]
        lines.append('- %s: motion difference %.6g%%; incremental base wrench %.6g%%; elastic connection force %.6g%%. Native residual %.6g; energy ledger error after support quadrature %.6g.' %
                     (c['id'],100*finest['relative_body_motion_difference'],100*finest['relative_incremental_support_wrench_difference'],100*finest['relative_incremental_connection_force_difference'],energy['maximum_projected_residual'],energy['maximum_energy_error_after_support_quadrature']))
        if 'mode_tracking' in c:lines.append('  - Payload kinetic mode correspondence: '+', '.join('%d→%d MAC %.4g (%s)'%(x['previous_mode'],x['current_mode'],x['payload_kinetic_mac'],x['status']) for x in c['mode_tracking']['matches']))
    lines+=['','## Properties and remaining limits','',r['mass_scope'],'',r['damping_scope'],'',r['durability_scope'],'',
            'Each configuration retains the native model, explicit masses, static gravity result, K/M/C and expansion, all accepted-tick selected quantities, final checkpoints and confidence diagnostics. Paired time grids compare common ticks, not continuous extrema. No shell/wood/slide material calibration, friction/contact switching, drawer travel, stops or impact is implied.','']
    return '\n'.join(lines)
