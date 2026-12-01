"""Synthetic effective layer inputs; not a neoprene material prescription."""
from mounting_fixtures import cabinet, basis


def layered(rigid=False, bypass=True):
    d = cabinet(rigid)
    d['parts'].append(dict(id='pads',role='interface_layer',member_ids=[],node_ids=[],basis=basis(
        'Synthetic massless lumped layer; effective moduli are assumed, not neoprene data'),source_refs=[]))
    d['compliant_interfaces'] = []
    joints = {j['id']:j for j in d['model']['connections']}
    for v in d['interfaces']:
        if not v['id'].startswith('mount_'):
            continue
        joints[v['connection_id']]['stiffness'] = [0]*6
        v['behavior'] = 'linear_layer_group';v['stack'].append('pads')
        v['stiffness_basis'] = basis('Derived linear layer plus declared parallel bolt path; no contact or preload')
        group = dict(id='pad_'+v['id'][6:],interface_id=v['id'],
                     layer=dict(part_id='pads',normal_behavior='bilateral_linear',area_m2=.0025,thickness_m=.003,
                                normal_modulus_pa=1.2e6,shear_moduli_pa=[.3e6,.3e6],maximum_abs_strain=.1,
                                basis=basis('Synthetic effective compression/shear moduli and assumed strain range; no physical material qualification')),
                     bypasses=[])
        if bypass:
            group['bypasses'].append(dict(id='bolt',part_id='inserts',stiffness_n_per_m=[2e6,.75e6,.75e6],
                                         basis=basis('Synthetic bolt/sleeve bypass stiffness; no clamp, friction or hardware calibration')))
        d['compliant_interfaces'].append(group)
    return d
