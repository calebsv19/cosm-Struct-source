"""Gravity diagnostic semantics and immutable, solver-free lifecycle."""
import argparse,copy,json,shutil,sys,tempfile
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from brace_gravity.runner import read,run
from brace_gravity.author import mesh,apply,check_model
from brace_gravity.analysis import compare_loaded
from confidence.contract import CONTRACT
from confidence.gravity import assess
from loaded_braced_assembly import read_record
from ss4.contracts import Refusal

def qualify(a):
    checks=0
    def check(value,label):
        nonlocal checks
        assert value,label
        checks+=1
    def refuses(f,label):
        try:f()
        except (Refusal,ValueError):check(True,label)
        else:raise AssertionError(label)
    r=read(a.workspace);check(all(r['summary'][k]=='within_tolerances' for k in ('mesh','previous_mesh_pair','time_step','modes','energy')),'Actual fine comparisons pass')
    check(r['time_step']['0.001-to-0.0005']['status']=='needs_refinement','Coarse time step still fails unchanged tolerance')
    check(r['free_coordinates']=={'5':218,'7':230,'9':242,'10':248},'Selective refinement stays below native limit')
    limits=CONTRACT['limits'];base,masses=mesh(10);p=read_record(a.workspace,'projection-u10')['result'];scene,ledger,meta=apply(base,masses,p);mass=r['gravity']['10']['inventory_mass_kg']
    check(assess(scene,masses,mass,ledger,limits)['status']=='complete','Real complete gravity')
    check(assess(base,masses,mass,None,limits)['status']=='unknown','Absent attribution remains unknown')
    wrong=copy.deepcopy(ledger);wrong['weight_allocations']=wrong['weight_allocations'][:6];check(assess(scene,masses,mass,wrong,limits)['status']!='complete','Missing member attribution is not complete')
    check(assess(scene,masses,mass+1,ledger,limits)['status']=='inconsistent_attribution','Wrong mass rejected')
    wrong=copy.deepcopy(scene);wrong['loads'][-1]['components'][2]+=1;refuses(lambda:check_model(wrong,masses,p),'Changed generated couple rejected')
    fine=read_record(a.workspace,'history-u10-250us');coarse=read_record(a.workspace,'history-u9-250us');p9=read_record(a.workspace,'projection-u9')['result'];before=json.dumps([fine,coarse],sort_keys=True)
    result=compare_loaded(coarse,fine,p9,p,limits,'mesh');check(result['status']=='within_tolerances','Verified physical load law compares across generated nodal arrays');check(json.dumps([fine,coarse],sort_keys=True)==before,'Comparison never rewrites native inputs/results')
    wrong=copy.deepcopy(fine);s=json.loads(wrong['model_text']);s['loads'][-1]['components'][1]+=1;wrong['model_text']=json.dumps(s);refuses(lambda:compare_loaded(coarse,wrong,p9,p,limits,'mesh'),'Changed generated load cannot disappear in normalization')
    with patch('brace_gravity.runner.execute',side_effect=AssertionError('Advanced trajectory')),patch('brace_gravity.runner.mode_run',side_effect=AssertionError('Solved modes')),patch('brace_gravity.runner.project',side_effect=AssertionError('Recompiled gravity')):
        check(run(a.nonlinear_native,a.modes_native,a.gravity_native,a.workspace,True)==r,'Completed resume is solver-free')
        with tempfile.TemporaryDirectory(prefix='brace-gravity-lifecycle-') as tmp:
            partial=Path(tmp)/'partial';partial.mkdir()
            for source in a.workspace.glob('*-result.json'):shutil.copy2(source,partial/source.name)
            shutil.copy2(a.workspace/'contract.json',partial/'contract.json')
            resumed=run(a.nonlinear_native,a.modes_native,a.gravity_native,partial,True);check(resumed['summary']==r['summary'],'Interrupted analysis resumes exact native records')
            isolated=Path(tmp)/'isolated';isolated.mkdir();shutil.copy2(a.workspace/'assessment.json',isolated/'assessment.json');check(read(isolated)==r,'Isolated sealed assessment needs no solver')
            text=(isolated/'assessment.json').read_text();(isolated/'assessment.json').write_text(text.replace('within_tolerances','wrong',1));refuses(lambda:read(isolated),'Tampered assessment rejected')
    return dict(checks=checks)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--workspace',type=Path,required=True);p.add_argument('--nonlinear-native',type=Path,required=True);p.add_argument('--modes-native',type=Path,required=True);p.add_argument('--gravity-native',type=Path,required=True);print(json.dumps(qualify(p.parse_args()),indent=2))
