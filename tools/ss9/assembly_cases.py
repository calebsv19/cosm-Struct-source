"""Exact prescribed inputs; neutral codec rows are not thermal observations."""
from ss4.contracts import require

TEMPERATURE_FIELDS = ('temperature_k', 'stress_free_temperature_k', 'expansion_per_k')

def cases(spec, traces, mapping, model, times):
    mapped = {r['member']: r for r in mapping}
    output = []
    for time in times:
        indices = {r['source_id']: r['sample'] for r in time['sources']}; rows = []
        for member in model['members']:
            row = mapped.get(member['id'])
            if row:
                value = traces[row['source_id']]['samples'][indices[row['source_id']]][row['source_cell_index']]
                t = float.fromhex(value)
                rows.append(dict(member=member['id'], temperature_k=t, stress_free_temperature_k=row['stress_free_temperature_k'], expansion_per_k=row['expansion_per_k']))
            else:
                # Existing core requires every member. This explicit codec row has
                # zero eigenstrain; its numerical zeros are never physical readings.
                rows.append(dict(member=member['id'], temperature_k=0, stress_free_temperature_k=0, expansion_per_k=0))
        output.append(dict(**time, thermal=dict(schema='structural_sim_prescribed_member_temperature_v1', members=rows),
                           mechanical_only_members=[m['id'] for m in model['members'] if m['id'] not in mapped]))
    return output

def physical_result(result, neutral):
    for row in result['members']:
        if row['id'] in neutral:
            require(row['thermal_strain'] == 0, 'Mechanical-only member acquired thermal strain', 'corrupt_result')
            for key in TEMPERATURE_FIELDS: row.pop(key, None)
            row['thermal_input_kind'] = 'mechanical_only_zero_eigenstrain'
        else: row['thermal_input_kind'] = 'mapped_observation'
    return result
