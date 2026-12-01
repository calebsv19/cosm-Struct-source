"""Link the fault-controlled real frame worker against qualified native objects."""
import argparse,json,pathlib,shlex,subprocess
p=argparse.ArgumentParser();p.add_argument('--gui-dir',type=pathlib.Path,required=True);p.add_argument('--output',type=pathlib.Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True);r=pathlib.Path(__file__).resolve().parents[1];record=json.loads((a.gui_dir/'gui_identity.json').read_text());sources=[]
for source in record['inputs']:
 if source==record['numerical_archive']:break
 if source.endswith(('.c','.m')):sources.append(source)
objects=[str(a.gui_dir/(str(i)+'.o')) for i,s in enumerate(sources) if not s.endswith(('/src/desktop/main.m','/src/plastic_frame/worker.c'))];assert all(pathlib.Path(p).exists() for p in objects)
obj=a.output/'test.o';subprocess.run(['/usr/bin/clang',*record['compile_flags'],'-std=c11','-c',str(r/'tests/plastic_worker_l3.c'),'-o',str(obj)],check=True)
dep=r/'build/gui-inputs';libs=shlex.split(subprocess.check_output(['pkg-config','--libs','sdl2','SDL2_ttf','vulkan'],text=True));extra=['-fsanitize=address,undefined'] if '-fsanitize=address,undefined' in record['compile_flags'] else [];binary=a.output/'test'
subprocess.run(['/usr/bin/clang',*extra,str(obj),*objects,record['numerical_archive'],*[x for x in record['link_command'] if x.endswith(('/libvkrenderer.a','/libvkruntime.a'))],*libs,'-framework','Cocoa','-framework','Metal','-framework','QuartzCore','-framework','CoreText','-framework','CoreGraphics','-lm','-o',str(binary)],check=True)
subprocess.run([str(binary),str(r/'examples/plastic_frame_portal.json'),str(r/'examples/frame_break_motion.json'),str(r/'examples/progressive_frame.json')],check=True,timeout=60)
