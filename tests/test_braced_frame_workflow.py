"""Verify delivered records, offline replay and occupied-output protection."""
import argparse
import csv
import json
import sys
from pathlib import Path
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from braced_frame_assembly import run, model, encoded
from ss4.dispatch import Workbench

p=argparse.ArgumentParser();p.add_argument('--workspace',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
a=p.parse_args();ws=a.workspace.resolve();summary=json.loads((ws/'summary.json').read_text());checks=0
def check(value,label):
    global checks
    checks+=1
    assert value,label

with patch('ss7.engine.NativeSession',side_effect=AssertionError('Offline operation invoked solver')):
    wb=Workbench(ws,'/unavailable-native')
    for label in ('braced','unbraced'):
        read=wb.execute('read_dynamic',dict(request_id=f'{label}-pulse',attempt_id='initial'))
        check(read['status']=='completed' and read['accepted_tick']==2000,'Complete history')
        retry=wb.execute('run_dynamic',dict(path=f'{label}-pulse.json'))
        check(retry['replayed'] and retry['head_sha256']==read['head_sha256'],'Same request reuses sealed history without solve')
        history=wb.execute('read_dynamic_history',dict(request_id=f'{label}-pulse',attempt_id='initial'))
        check(len(history['frames'])==101,'Retained sample count')
        check(read['governing']==summary['dynamic'][label]['governing'],'Published all-tick envelope')
        peak=read['governing']['u_0']['maximum']
        check(peak['tick']%20!=0,'All-tick maximum is between stored samples')
        csv_rows=list(csv.reader((ws/f'{label}-roof-response.csv').open()))
        check(len(csv_rows)==102,'Readable CSV includes101 samples plus heading')
        check(csv_rows[0][2]=='roof_left_ux_m','Physical node/component label')
        statics=json.loads((ws/'static-results.json').read_text())
        check(statics[f'{label}-combined']['diagnostics']['force_balance_n']<1e-6,'Delivered static balance')
    try:
        run('/unavailable-native',ws)
    except FileExistsError:
        check(True,'Occupied output refused before native use')
    else:
        raise AssertionError('Occupied output overwritten')
for name,braced,loading in [('braced_frame_assembly.json',True,'combined'),('braced_frame_lateral.json',True,'lateral'),('unbraced_frame_assembly.json',False,'combined')]:
    check((ROOT/'examples'/name).read_bytes()==encoded(model(4,braced,loading)),'Delivered editable scene matches selected generator')
for line in summary['static']['braced-lateral']['cuts']:
    check(abs(line['imbalance_n'])<1e-6 and abs(line['vertical_imbalance_n'])<1e-6 and abs(line['moment_imbalance_nm'])<1e-6,'Delivered three-component story cut')
a.output.write_text(json.dumps(dict(passed=True,checks=checks,solver_disabled=True),indent=2)+'\n')
print(f'Braced assembly workflow: {checks} checks pass (solver disabled)')
