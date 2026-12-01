"""Compile the retained-history unit driver against exact native GUI objects."""
import argparse,json,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--gui-dir',type=Path,required=True);p.add_argument('--history',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();root=Path(__file__).resolve().parents[1];r=json.loads((a.gui_dir/'gui_identity.json').read_bytes());sources=[]
for key in r['inputs']:
 if key.endswith(('.c','.m')):sources.append(Path(key))
 else:break
# build_gui lists all translation units first, ending with cJSON.c.
main=next(i for i,s in enumerate(sources) if s==root/'src/desktop/main.m');objects=[str(a.gui_dir/(str(i)+'.o')) for i in range(len(sources)) if i!=main];driver=a.output.with_suffix('.o');flags=[x for x in r['compile_flags'] if not x.startswith('-DSS_GUI_')];subprocess.run(['/usr/bin/clang',*flags,'-std=c11','-c',str(root/'tests/history_playback_test.c'),'-o',str(driver)],check=True);libs=subprocess.check_output(['pkg-config','--libs','sdl2','SDL2_ttf','vulkan'],text=True).split();dep=root/'build/gui-inputs';subprocess.run(['/usr/bin/clang',str(driver),*objects,*([r['numerical_archive']] if 'numerical_archive' in r else []),str(dep/'vk_renderer/build/lib/libvkrenderer.a'),str(dep/'vk_runtime/build/lib/libvkruntime.a'),*libs,'-framework','Cocoa','-framework','Metal','-framework','QuartzCore','-framework','CoreText','-framework','CoreGraphics','-lm','-o',str(a.output)],check=True);subprocess.run([str(a.output),str(a.history)],check=True)
