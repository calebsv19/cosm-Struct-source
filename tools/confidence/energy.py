"""Energy, field closure and equation diagnostics on accepted native histories."""
import numpy as np
from .geometry import expansion,representatives

def assess(result,limits):
    if result.get('status')!='completed':return dict(status='incomplete',reason=result.get('diagnostic','No completed native history'))
    initial=result['held_energy_j'];held=np.asarray(result['equilibrium_internal'])-result['equilibrium_constraint'];T=expansion(result);eq=np.asarray(result['equilibrium_u']);scale=0.;closure=0.;field=0.;max_force=max_moment=0.;last_damping=0.;passive=True
    components=[result['full_order'][i]['component'] for i in representatives(result)]
    for s in result['samples']:
        held_work=float(held@(np.asarray(s['total_u'])-eq));motion=s['strain_energy_j']-initial-held_work+s['kinetic_energy_j'];excitation_work=s['external_work_j']-held_work;scale=max(scale,abs(motion),abs(excitation_work))
        expected=s['strain_energy_j']-initial+s['kinetic_energy_j']+s['damping_work_j']-s['external_work_j'];closure=max(closure,abs(expected-s['energy_defect_j']))
        recovered=sum(e['energy_j'] for e in s['members'])+sum(e['energy_j'] for e in s['connections']);field=max(field,abs(recovered-s['strain_energy_j'])/max(abs(s['strain_energy_j']),1e-20))
        projected=T.T@np.asarray(s['constraint'])
        max_force=max(max_force,max((abs(x) for x,c in zip(projected,components) if c<2),default=0));max_moment=max(max_moment,max((abs(x) for x,c in zip(projected,components) if c==2),default=0))
        passive=passive and s['damping_work_j']>=last_damping-limits['energy_defect_absolute_j'];last_damping=s['damping_work_j']
    defect=result['maximum_energy_defect_j'];relative=defect/scale if scale>1e-20 else None;energy_ok=defect<=limits['energy_defect_absolute_j'] or (relative is not None and relative<=limits['energy_defect_relative'])
    ok=energy_ok and passive and field<=limits['ledger_relative'] and closure<=limits['energy_defect_absolute_j']+limits['ledger_relative']*scale and max_force<=limits['force_residual_n']*1.01 and max_moment<=limits['moment_residual_nm']*1.01
    return dict(status='within_tolerances' if ok else 'needs_attention',all_tick_maximum_defect_j=defect,motion_energy_scale_j=scale,relative_defect=relative,ledger_absolute_discrepancy_j=closure,relative_recovered_energy_discrepancy=field,passive_damping=bool(passive),projected_force_residual_n=float(max_force),projected_moment_residual_nm=float(max_moment),scope='All-tick native defect / sampled motion-energy scale; field/force/ledger checks use retained samples. No physical damping calibration or convergence inference from residual alone.')
