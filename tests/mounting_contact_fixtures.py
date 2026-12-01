"""Separate synthetic opening, preload and friction assembly subjects."""
from mounting_layer_fixtures import layered


def contact_case(shortening=0., friction=0.):
    d=layered()
    for g in d['compliant_interfaces']:
        g['layer']['normal_behavior']='compression_only';g['layer']['initial_gap_m']=0.
        g['layer']['friction_coefficient']=friction
        g['bypasses'][0]['normal_rest_shift_m']=shortening
        g['bypasses'][0]['normal_behavior']='tension_only'
    d['contact_history']=dict(maximum_iterations=96,steps=[
        dict(id='seat',load_factor=0,preload_factor=1),dict(id='loaded',load_factor=1,preload_factor=1),
        dict(id='higher',load_factor=3,preload_factor=1),dict(id='unloaded',load_factor=0,preload_factor=1),
        dict(id='reverse',load_factor=-3,preload_factor=1),dict(id='returned',load_factor=0,preload_factor=1)])
    return d
