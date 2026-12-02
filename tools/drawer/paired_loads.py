"""Compare two observed load increments with a joint removal in each static configuration."""
from .load_trace import reaction_record
from .observations import solve
from .run import read
from review_wrench_reference import matches, minus, plus
from ss4.contracts import decode, digest, require


def compare_components(first,second,combined):
    summed = plus(first,second)
    require(all(len(v)==6 for v in (first,second,combined)), 'Expected six force/moment components')
    agrees = matches(summed[:3],combined[:3],2e-5) and matches(summed[3:],combined[3:],2e-6)
    return dict(first=first,second=second,summed=summed,combined=combined,
                difference=minus(summed,combined),agrees=agrees)


def partition(first,second,background):
    full = first['full']
    require(full==second['full'] and first['datum_world_m']==second['datum_world_m'],
            'Individual contributions refer to different models or moment references')
    cases = [full,first['background'],second['background'],background]
    supports = full['support_reactions']
    require(all(row['support_reactions'].keys()==supports.keys() for row in cases),'Support identities differ')
    def compare(values):
        on,no_first,no_second,neither = values
        return compare_components(minus(on,no_first),minus(on,no_second),minus(on,neither))
    rows = {node:compare([row['support_reactions'][node] for row in cases]) for node in supports}
    net = compare([row['about_drawer_datum'] for row in cases])
    failures = [node for node,row in rows.items() if not row['agrees']]
    return dict(status='agrees' if net['agrees'] and not failures else 'different',
                failed_supports=failures,supports=rows,resultant=net)


def compare_loads(bundle,payloads,binary):
    require(len(set(payloads))==2,'Select two distinct contents IDs')
    study = read(bundle,binary)
    identity = study['identity']
    configs = {}
    for name,rows in study['load_provenance'].items():
        require(all(pid in rows for pid in payloads),'Unknown contents ID')
        missing = [pid for pid in payloads if rows[pid]['status']=='unknown']
        if missing:
            configs[name] = dict(status='unknown',missing_observations=missing)
            continue
        first,second = [rows[pid] for pid in payloads]
        raw = (bundle/'cases'/name/'model.json').read_bytes()
        require(digest(raw)==first['full']['model_sha256'],'Reviewed configuration model changed')
        model = decode(raw)
        selected = {row['compiled_load']['id'] for row in (first,second)}
        kept = [load for load in model['loads'] if load['id'] not in selected]
        require(len(kept)==len(model['loads'])-2,'Expected two distinct observed nodal loads')
        unloaded = dict(model,loads=kept)
        native_result = solve(unloaded,binary,identity['native'])
        background = reaction_record(unloaded,first['datum_world_m'],native_result)
        configs[name] = dict(partition(first,second,background),datum_world_m=first['datum_world_m'],
                             without_both=background,observation_sha256=[r['observation_sha256'] for r in (first,second)])
    states = {v['status'] for v in configs.values()}
    status = 'different' if 'different' in states else 'unknown' if 'unknown' in states else 'agrees'
    return dict(schema='drawer_pair_review_v1',status=status,payload_order=payloads,study_sha256=identity['study_sha256'],
                native=identity['native'],configurations=configs)
