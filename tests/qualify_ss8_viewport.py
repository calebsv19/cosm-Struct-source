"""Compile the spatial view unit driver against exact source-bound GUI objects."""
import sys,json,subprocess,argparse
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--gui-dir',type=Path,required=True);p.add_argument('--views-dir',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();root=Path(__file__).resolve().parents[1];gui=a.gui_dir;out=a.output;identity=json.loads((gui/'gui_identity.json').read_bytes());sources=[]
for key in identity['inputs']:
 if key.endswith(('.c','.m')):sources.append(Path(key))
 else:break
objects=[str(gui/(str(i)+'.o')) for i,s in enumerate(sources) if s!=root/'src/desktop/main.m'];flags=[x for x in identity['compile_flags'] if not x.startswith('-DSS_GUI_')];driver=out.with_suffix('.o');subprocess.run(['/usr/bin/clang',*flags,'-std=c11','-c',str(root/'tests/spatial_view_test.c'),'-o',str(driver)],check=True);dep=root/'build/gui-inputs';libs=subprocess.check_output(['pkg-config','--libs','sdl2','SDL2_ttf','vulkan'],text=True).split();subprocess.run(['/usr/bin/clang',*(['-fsanitize=address,undefined'] if '-fsanitize=address,undefined' in flags else []),str(driver),*objects,*([identity['numerical_archive']] if 'numerical_archive' in identity else []),str(dep/'vk_renderer/build/lib/libvkrenderer.a'),str(dep/'vk_runtime/build/lib/libvkruntime.a'),*libs,'-framework','Cocoa','-framework','Metal','-framework','QuartzCore','-framework','CoreText','-framework','CoreGraphics','-lm','-o',str(out)],check=True)
for name in ['study','history','overlay']:subprocess.run([str(out),str(a.views_dir/(name+'-view.json'))],check=True)

# The existing planar viewport driver links the same complete GUI object set.
legacy=out.with_name(out.name+'-planar');driver=legacy.with_suffix('.o')
subprocess.run(['/usr/bin/clang',*flags,'-std=c11','-c',str(root/'tests/viewport_geometry_test.c'),'-o',str(driver)],check=True)
subprocess.run(['/usr/bin/clang',*(['-fsanitize=address,undefined'] if '-fsanitize=address,undefined' in flags else []),str(driver),*objects,*([identity['numerical_archive']] if 'numerical_archive' in identity else []),str(dep/'vk_renderer/build/lib/libvkrenderer.a'),str(dep/'vk_runtime/build/lib/libvkruntime.a'),*libs,'-framework','Cocoa','-framework','Metal','-framework','QuartzCore','-framework','CoreText','-framework','CoreGraphics','-lm','-o',str(legacy)],check=True)
subprocess.run([str(legacy),str(root)],check=True)
