"""Frozen assembly presentation, no numerical advancement or executable dependency."""
from ss4.contracts import require, decode, encode, digest, MAX_RESULT
from ss8.viewer import frame
from .fields import enrich


def frames(ws, saved, case_index=None):
    require(case_index is None or type(case_index) is int and 0 <= case_index < 64, 'Assembly case index must be0..63')
    model_bytes=ws.read(saved['model_path']);model=decode(model_bytes);output=[];total=0
    for snapshot, entry in zip(saved['snapshots'],saved['receipt']['cases']):
        if case_index is not None and snapshot['case_index']!=case_index:continue
        require(digest(model_bytes)==snapshot['model_sha256'],'Frozen model changed','corrupt_result')
        raw=ws.read('thermal_runs/'+saved['receipt']['request_id']+'/'+entry['thermal_path'])
        require(digest(raw)==snapshot['thermal_sha256'],'Frozen temperature input changed','corrupt_result')
        temperatures={x['member']:x for x in decode(raw)['members']}
        cells=[dict(row,**{k:temperatures[row['member']][k] for k in ('temperature_k','stress_free_temperature_k','expansion_per_k')}) for row in saved['mapping']]
        time={k:snapshot[k] for k in ('case_index','time_num','time_den','sources')}
        for cell in cells:cell['source_sample']=next(x['sample'] for x in time['sources'] if x['source_id']==cell['source_id'])
        # sample is a private compatibility cursor for the existing frame loop;
        # public assembly inspection/display/control always names case_index.
        cursor=dict(sample=time['case_index'],**time,identity_kind='assembly_case')
        f=frame(model,snapshot['result'],f"assembly case {time['case_index']} | {time['time_num']}/{time['time_den']} s",dict(time_s=time['time_num']/time['time_den'],**cursor))
        f.update(thermal_sample=cursor,cells=cells,assembly=dict(members=saved['member_classification'],sources=saved['receipt']['source_provenance'],global_case=time))
        enrich(f);total+=len(encode(f));require(total<=MAX_RESULT,'Assembly presentation bound','capacity');output.append(f)
    return output


def provenance(saved):
    receipt=saved['receipt']
    return dict(request_id=receipt['request_id'],receipt_sha256=digest(encode(receipt)),native=receipt['native'],
                source=dict(binding_sources=receipt['source_provenance'],mapping_sha256=receipt['files']['map.json']))


def inspect(ws, rid, case_index):
    from .history import read
    saved=read(ws,rid);require(saved['schema']=='structural_sim_thermal_assembly_readback_v1','Assembly study required','unsupported')
    selected=frames(ws,saved,case_index);require(selected,'Case is not retained','not_found')
    result=dict(schema='structural_sim_thermal_assembly_inspection_v1',request_id=rid,case_index=case_index,provenance=provenance(saved),frame=selected[0],physical_time_advance=False)
    require(len(encode(result))<=MAX_RESULT,'Assembly inspection bound','capacity');return result


def compatible(a,b):
    require(a.get('time_identity')==b.get('time_identity')=='assembly_case','Cannot compare assembly and single-member time identities','unsupported')
    def bindings(x):return dict(mapping_sha256=x['mapping_sha256'],binding_sources=[{k:v for k,v in s.items() if k!='validator'} for s in x['binding_sources']])
    require(encode(bindings(a['provenance']['source']))==encode(bindings(b['provenance']['source'])),'Comparison source/binding set differs','unsupported')
    for x,y in zip(a['frames'],b['frames']):
        for key in ('members','global_case'):require(encode(x['assembly'][key])==encode(y['assembly'][key]),'Comparison assembly/time/classification differs','unsupported')
