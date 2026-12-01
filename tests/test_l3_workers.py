"""Real owner loops under deterministic pressure and real subprocess teardown."""
import argparse,pathlib,shlex,subprocess
p=argparse.ArgumentParser();p.add_argument('--output',type=pathlib.Path,required=True);a=p.parse_args();a.output=a.output.resolve();a.output.mkdir(parents=True,exist_ok=True)
r=pathlib.Path(__file__).resolve().parents[1];shared=r.parents[1]/'shared';dep=r/'build/gui-inputs'
includes=[r/'include',shared/'shape/external/cjson']+list((shared/'core').glob('*/include'))+list((dep/'core').glob('*/include'))+list((dep/'kit').glob('*/include'))+[dep/'vk_renderer/include',dep/'vk_runtime/include']
flags=['-std=c11','-Wall','-Wextra','-Werror','-g','-O1',*shlex.split(subprocess.check_output(['pkg-config','--cflags','sdl2'],text=True)),*['-I'+str(x) for x in includes]]
for mode in ['normal','sanitize']:
 extra=['-fsanitize=address,undefined','-fno-omit-frame-pointer'] if mode=='sanitize' else []
 for name,sources in [('beam',['tests/beam_worker_l3.c']),('process',['tests/async_process_l3.c','src/desktop/async_process.c']),('process-allocation',['tests/async_allocation_l3.c'])]:
  out=a.output/(name+'-'+mode);subprocess.run(['clang',*flags,*extra,'-DSS_L3_FIXED',*[str(r/s) for s in sources],'-lm','-o',str(out)],check=True);subprocess.run([str(out)],check=True,timeout=30)
