"""Contained strict and sanitizer qualification of the real scene worker."""
import argparse, pathlib, shlex, subprocess
p=argparse.ArgumentParser();p.add_argument('--output',type=pathlib.Path,required=True);p.add_argument('--reproduce',action='store_true');a=p.parse_args()
r=pathlib.Path(__file__).resolve().parents[1];w=r.parents[1];dep=r/'build/gui-inputs';shared=w/'shared';a.output.mkdir(parents=True,exist_ok=True)
includes=[r/'include',shared/'shape/external/cjson']+list((shared/'core').glob('*/include'))+list((dep/'core').glob('*/include'))+list((dep/'kit').glob('*/include'))+[dep/'vk_renderer/include',dep/'vk_runtime/include']
sdl=shlex.split(subprocess.check_output(['pkg-config','--cflags','sdl2'],text=True))
for mode in (['reproduce'] if a.reproduce else ['normal','sanitize']):
 out=a.output/mode
 cmd=['/usr/bin/clang','-std=c11','-Wall','-Wextra','-Werror','-Wno-deprecated-declarations','-g','-O1',*sdl,*['-I'+str(x) for x in includes],str(r/'tests/scene_worker_l3.c'),'-lm','-o',str(out)]
 if mode=='sanitize':cmd+=['-fsanitize=address,undefined','-fno-omit-frame-pointer']
 subprocess.run(cmd,check=True);subprocess.run([str(out),*(['reproduce'] if a.reproduce else [])],check=True,timeout=30)
