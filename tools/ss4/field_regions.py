"""Copied raw panel samples in an explicit model-space box; no solver calls."""
import math
from .contracts import require, identifier
from .results import read_case

QUANTITIES = {
    'membrane_2d': {'stress_sx_sy_txy_pa': 'Pa', 'material_stress_pa': 'Pa'},
    'plate_2d': {'top_stress_pa': 'Pa', 'bottom_stress_pa': 'Pa',
                 'material_top_stress_pa': 'Pa', 'moment_nm_per_m': 'N*m/m'},
}


def field_region(ws, request_id, case_id, panel_id, quantity, component, bounds):
    identifier(panel_id)
    require(isinstance(quantity, str), 'Quantity must name a raw panel field')
    require(type(component) is int and 0 <= component < 3, 'Component must be 0, 1 or 2')
    require(isinstance(bounds, list) and len(bounds) == 4 and
            all(type(v) in (int, float) and math.isfinite(v) for v in bounds),
            'Bounds must be four finite model-space coordinates in metres')
    x0, y0, x1, y1 = bounds
    require(x0 < x1 and y0 < y1, 'Bounds must have positive area')
    record, case_hash, _ = read_case(ws, request_id, case_id)
    require(record['status'] == 'ok', 'Case has no accepted fields', 'result_unavailable')
    result = record['result']
    profile = result.get('profile', 'frame_2d')
    require(profile in QUANTITIES and quantity in QUANTITIES[profile],
            'Quantity is not an admitted raw panel field', 'unsupported')
    require(panel_id in [p['id'] for p in result['panels']], 'Unknown panel', 'not_found')
    cells = {c['id'] for c in result['mesh']['cells'] if c['panel_id'] == panel_id}
    samples = []
    for cell in result['cells']:
        if cell['id'] not in cells:
            continue
        for index, point in enumerate(cell['points']):
            x, y = point['x_m'], point['y_m']
            value = point[quantity][component]
            require(all(type(v) in (int, float) and math.isfinite(v) for v in (x, y, value)),
                    'Nonfinite raw sample', 'corrupt_result')
            if x0 <= x <= x1 and y0 <= y <= y1:
                samples.append(dict(cell_id=cell['id'], point_index=index,
                                    x_m=x, y_m=y, value=value))
    require(samples, 'Region contains no saved integration-point samples', 'result_unavailable')
    return dict(schema='structural_sim_field_region_v1', request_id=request_id,
                case_id=case_id, case_sha256=case_hash, panel_id=panel_id,
                quantity=quantity, component=component, units=QUANTITIES[profile][quantity],
                bounds_m=bounds, samples=samples, sample_count=len(samples),
                minimum=min(samples, key=lambda p: p['value']),
                maximum=max(samples, key=lambda p: p['value']),
                absolute_peak=max(samples, key=lambda p: abs(p['value'])),
                scope='raw saved integration-point samples in model-axis box; no interpolation or strength assessment',
                mesh_accuracy_verified=False, physical_time_advance=False)
