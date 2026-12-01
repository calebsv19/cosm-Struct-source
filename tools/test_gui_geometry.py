"""Contained C11/ASan/UBSan/null-render tests of the actual viewport/input/render modules."""
import argparse,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args();root=Path(__file__).resolve().parents[1];dep=root/'build/gui-inputs';out=a.output.resolve();out.mkdir(parents=True,exist_ok=True)
sources=[root/'tests/viewport_geometry_test.c',root/'src/viewport/view.c',root/'src/inspection/entities.c',root/'src/inspection/snapshot.c',root/'src/render/geometry.c',root/'src/results/fields.c',root/'src/results/study.c',root/'src/render/physical.c',root/'src/input/navigation.c',root/'src/ui/shell.c',root/'../../shared/shape/external/cjson/cJSON.c',*[dep/f'core/{n}/src/{n}.c' for n in ['core_base','core_font','core_theme','core_viewport2d']],*[dep/'kit/kit_render/src'/n for n in ['kit_render.c','kit_render_command_validation.c','kit_render_backend_null.c','kit_render_backend_vk.c']],dep/'kit/kit_ui/src/kit_ui.c']
includes=[root/'../../shared/shape/external/cjson',*[dep/f'core/{n}/include' for n in ['core_base','core_font','core_theme','core_viewport2d']],dep/'kit/kit_render/include',dep/'kit/kit_ui/include']
flags=['-std=c11','-Wall','-Wextra','-Werror','-Wno-deprecated-declarations','-DKIT_RENDER_ENABLE_VK_BACKEND=0',*['-I'+str(v) for v in includes],*subprocess.check_output(['pkg-config','--cflags','sdl2'],text=True).split()];libs=subprocess.check_output(['pkg-config','--libs','sdl2'],text=True).split()
for name,extra in [('strict',[]),('sanitizer',['-fsanitize=address,undefined','-fno-omit-frame-pointer'])]:
 binary=out/name;subprocess.run(['/usr/bin/clang',*flags,*extra,*map(str,sources),*libs,'-lm','-o',str(binary)],check=True);subprocess.run([str(binary),str(root)],check=True)
