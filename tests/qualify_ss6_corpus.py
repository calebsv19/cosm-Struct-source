"""SS6.8 two fresh builds and a consolidated optional comparison corpus."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]


def compare(a,b,path='root'):
    ignored={'elapsed_s','binary_sha256','q2_fields_sha256'}
    if isinstance(a,dict):
        assert isinstance(b,dict) and a.keys()==b.keys(),path
        for k in a:
            if k not in ignored:compare(a[k],b[k],path+'.'+k)
    elif isinstance(a,list):
        assert isinstance(b,list) and len(a)==len(b),path
        for i,(x,y) in enumerate(zip(a,b)):compare(x,y,path+f'[{i}]')
    elif type(a) in (int,float) and type(b) in (int,float):
        assert math.isfinite(a) and math.isfinite(b) and math.isclose(a,b,rel_tol=1e-12,abs_tol=1e-14),(path,a,b)
    else:assert a==b,(path,a,b)


def main():
    p=argparse.ArgumentParser();p.add_argument('--output-root',type=Path,required=True);p.add_argument('--reference-python',required=True);a=p.parse_args();out=a.output_root.resolve();out.mkdir(parents=True,exist_ok=False)
    suites=[('frame','qualify_opensees.py'),('membrane_discrete','qualify_membrane_opensees.py'),
            ('membrane_continuum','qualify_membrane_continuum.py'),('membrane_boundaries','qualify_membrane_boundaries.py'),
            ('plate_discrete','qualify_plate_opensees.py'),('plate_continuum','qualify_plate_continuum.py'),
            ('plate_modes','qualify_plate_modes.py'),('plate_behavior','qualify_plate_behavior.py'),
            ('orthotropic','qualify_ss6_orthotropic.py'),('assemblies','qualify_ss6_assemblies.py')]
    rows=[]
    def run(command,log):
        with log.open('w') as stream:subprocess.run(command,cwd=ROOT,stdout=stream,stderr=subprocess.STDOUT,check=True)
    for repeat in ['A','B']:
        base=out/repeat;base.mkdir();build=base/'build'
        run(['make',f'BUILD_DIR={build}','build','test-headers'],base/'build.log')
        shared=ROOT/'../../shared';bridge=base/'bridge'
        run(['make','-C',str(shared/'core/core_structural'),f'BUILD_DIR={bridge}','CFLAGS=-std=c11 -Wall -Wextra -Werror -O2 -fPIC','build'],base/'bridge.log')
        run(['/usr/bin/clang','-dynamiclib','-I'+str(shared/'core/core_structural/include'),'-I'+str(shared/'core/core_base/include'),str(shared/'core/core_structural/tests/plate_qualification_bridge.c'),str(bridge/'libcore_structural.a'),'-lm','-o',str(base/'plate_bridge.so')],base/'bridge-link.log')
        for name,script in suites:
            directory=base/name;directory.mkdir();report=directory/'report.json'
            command=[a.reference_python,'-B',str(ROOT/'tests'/script)]
            command += ['--bridge',str(base/'plate_bridge.so')] if name=='plate_modes' else ['--binary',str(build/'bin/structural_sim')]
            command += ['--output',str(report)]
            print(repeat,name,'starting',flush=True);run(command,directory/'run.log')
            value=json.loads(report.read_text());rows.append(dict(repeat=repeat,suite=name,report=str(report),sha256=hashlib.sha256(report.read_bytes()).hexdigest(),checks=value.get('checks',value.get('comparisons')),cases=len(value.get('cases',value.get('element_cases',value.get('studies',[]))))))
            print(repeat,name,'pass',flush=True)
    exact_native=0
    for name,_ in suites:
        x=json.loads((out/'A'/name/'report.json').read_text());y=json.loads((out/'B'/name/'report.json').read_text());compare(x,y,name)
        # Retain exact native digests where available; reference numeric comparison is tighter than accuracy gates.
        if 'inputs' in x:
            assert [(v['name'],v['sha256'],v['result_sha256']) for v in x['inputs']]==[(v['name'],v['sha256'],v['result_sha256']) for v in y['inputs']]
            exact_native+=len(x['inputs'])
        if name=='membrane_discrete':
            assert [v['native_output_sha256'] for v in x['cases']]==[v['native_output_sha256'] for v in y['cases']];exact_native+=len(x['cases'])
    identities=[json.loads((out/r/'build/build_identity.json').read_text()) for r in ['A','B']]
    assert identities[0]['inputs']==identities[1]['inputs']
    report=dict(schema='structural_sim_ss6_comparison_corpus_v1',scope='SS6.8',status='pass',ss6_qualified=False,repeats=2,suites=rows,exact_repeated_native_cases=exact_native,reference_repeat_relative=1e-12,reference_repeat_absolute=1e-14,ignored_repeat_metadata=['elapsed_s','binary_sha256','q2_fields_sha256'],source_inputs=identities[0]['inputs'],compiler=identities[0]['compiler_version'],assumptions='Existing phase accuracy budgets unchanged; optional references never runtime dependencies')
    (out/'corpus.json').write_text(json.dumps(report,indent=2)+'\n');print('SS6.8 corpus/repeats pass',exact_native,'exact native cases',flush=True)


if __name__=='__main__':main()
