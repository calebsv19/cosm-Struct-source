"""Deterministic SS6.4/5 model authors. No solver execution at import."""
import copy
import math
from membrane_qualification_models import tension
from plate_qualification_models import plate


def chain(profile, count=3, nx=4, ny=4, height=1, elastic=False, varied=False):
    model = tension(nx, ny) if profile == 'membrane_2d' else plate(nx, ny)
    model.update(nodes=[], panels=[], regions=[], supports=[], region_supports=[],
                 attachments=[], loads=[], gravity_m_s2=[0, 0, 0])
    template = model['materials'][0]
    model['materials'] = []
    for i in range(count):
        mid, pid = f'mat{i}', f'panel{i}'
        material = copy.deepcopy(template)
        material.update(id=mid, poisson_ratio=0)
        if varied:
            material['youngs_modulus_pa'] *= [1, 2, .5][i % 3]
        model['materials'].append(material)
        ids = [f'p{i}_{j}' for j in range(4)]
        model['nodes'] += [dict(id=id_, x_m=x, y_m=y) for id_, (x, y) in zip(
            ids, [(i, 0), (i + 1, 0), (i + 1, height), (i, height)])]
        thickness = .02 * ([1, 1.5, .75][i % 3] if varied else 1)
        model['panels'].append(dict(id=pid, nodes=ids, material=mid, thickness_m=thickness,
                                    divisions_x=nx, divisions_y=ny))
        for edge in [1, 3]:
            model['regions'].append(dict(id=f'{pid}_e{edge}', panel=pid, edge=edge,
                                         start=0, end=1))
        if i:
            mask = 3 if profile == 'membrane_2d' else 56
            stiffness = [1e8, 1e8, 0] if profile == 'membrane_2d' else [1e8, 1e4, 1e4]
            model['attachments'].append(dict(id=f'joint{i}', region_a=f'panel{i-1}_e1',
                region_b=f'{pid}_e3', kind='elastic' if elastic else 'rigid',
                dof_mask=mask, stiffness=stiffness if elastic else [0, 0, 0]))
    model['region_supports'] = [dict(id='root', region='panel0_e3',
                                    dof_mask=3 if profile == 'membrane_2d' else 56)]
    if profile == 'membrane_2d':
        model['loads'] = [dict(id='pull', target=f'panel{count-1}_e1', kind='edge_line',
                              components=[1000 / height, 0, 0, 0, 0, 0], pressure_pa=0)]
    else:
        model['loads'] = [dict(id='couple', target=f'panel{count-1}_e1', kind='edge_line',
                              components=[0, 0, 0, 0, 0, -1], pressure_pa=0)]
    return model


def rotate(model, angle):
    value = copy.deepcopy(model)
    c, s = math.cos(angle), math.sin(angle)
    for node in value['nodes']:
        x, y = node['x_m'], node['y_m']
        node.update(x_m=c * x - s * y + .7, y_m=s * x + c * y - .2)
    for panel in value['panels']:
        panel['material_angle_rad'] = panel.get('material_angle_rad', 0) + angle
    for load in value['loads']:
        for a, b in [(0, 1), (4, 5)]:
            x, y = load['components'][a:b+1]
            load['components'][a:b+1] = [c * x - s * y, s * x + c * y]
    for support in value.get('region_supports', []):
        support['edge_basis'] = True
    return value
