"""Link CP3 thermal and existing spatial drivers to exact source-bound GUI objects."""
import argparse, hashlib, json, subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--gui-dir',type=Path,required=True);p.add_argument('--views',type=Path,nargs='+',required=True);p.add_argument('--qualification-root',type=Path);p.add_argument('--secondary-audit',action='store_true');p.add_argument('--assembly-inspection',action='store_true');p.add_argument('--assembly-audit',action='store_true');p.add_argument('--output',type=Path,required=True);a=p.parse_args();root=Path(__file__).resolve().parents[1];gui=a.gui_dir;record=json.loads((gui/'gui_identity.json').read_bytes());sources=[]
assert all(hashlib.sha256(Path(k).read_bytes()).hexdigest()==v for k,v in record['inputs'].items()),'GUI source drift'
for k in record['inputs']:
 if k.endswith(('.c','.m')):sources.append(Path(k))
 else:break
objects=[str(gui/(str(i)+'.o')) for i,s in enumerate(sources) if s!=root/'src/desktop/main.m'];flags=[x for x in record['compile_flags'] if not x.startswith('-DSS_GUI_')];dep=root/'build/gui-inputs';libs=subprocess.check_output(['pkg-config','--libs','sdl2','SDL2_ttf','vulkan'],text=True).split();san=['-fsanitize=address,undefined'] if '-fsanitize=address,undefined' in flags else []
for test in (('thermal_assembly_audit_test',) if a.assembly_audit else ('thermal_assembly_inspection_test',) if a.assembly_inspection else ('thermal_secondary_audit_test',) if a.secondary_audit else ('thermal_qualification_test',) if a.qualification_root else ('thermal_navigation_test','spatial_view_test','thermal_combined_test')):
 out=a.output/test;out.parent.mkdir(parents=True,exist_ok=True);obj=out.with_suffix('.o');subprocess.run(['/usr/bin/clang',*flags,'-std=c11','-c',str(root/'tests'/f'{test}.c'),'-o',str(obj)],check=True);subprocess.run(['/usr/bin/clang',*san,str(obj),*objects,*([record['numerical_archive']] if 'numerical_archive' in record else []),str(dep/'vk_renderer/build/lib/libvkrenderer.a'),str(dep/'vk_runtime/build/lib/libvkruntime.a'),*libs,'-framework','Cocoa','-framework','Metal','-framework','QuartzCore','-framework','CoreText','-framework','CoreGraphics','-lm','-o',str(out)],check=True)
 for view in a.views:
  if test=='thermal_combined_test' and not json.loads(view.read_bytes()).get('comparison'):continue
  extra=[]
  if a.qualification_root:
   owned=a.qualification_root/view.stem;owned.mkdir(parents=True);extra=[str(owned)]
  subprocess.run([str(out),str(view),*extra],check=True)
