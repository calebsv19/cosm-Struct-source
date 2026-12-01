"""Build the explicit native SS5 target against pinned, isolated GUI inputs."""
import argparse,hashlib,json,os,subprocess,sys
from shared_inputs import gui_inputs
from gui_dependencies import observe, record, shared_dependencies, compiler_identity
from pathlib import Path
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--build-dir', type=Path, required=True)
parser.add_argument('--native', type=Path, required=True)
parser.add_argument('--shared-root', type=Path, required=True)
parser.add_argument('--gui-inputs', type=Path, required=True)
parser.add_argument('--state-root', type=Path, required=True)
parser.add_argument('--sanitize', action='store_true')
parser.add_argument('--reuse-dependencies', action='store_true')
a = parser.parse_args()
root = Path(__file__).resolve().parents[1]
dep = a.gui_inputs.resolve()
out = a.build_dir.resolve()
out.mkdir(parents=True, exist_ok=True)
native = a.native.resolve(strict=True)
state = a.state_root.resolve()
state.mkdir(parents=True, exist_ok=True)
shared = a.shared_root.resolve()
metadata = json.loads((root / 'SOURCE.json').read_text())
runtime_font=dep/'assets/fonts/Lato-Regular.ttf'
spatial_files = [
    f'core/{module}/{leaf}'
    for module in ('core_viewport3d', 'core_screen_pick')
    for leaf in (f'include/{module}.h', f'src/{module}.c', 'VERSION')
]
viewer_files = metadata['dependencies']['viewer']['files']
pinned_spatial = {name: viewer_files[name] for name in spatial_files}
dep = gui_inputs(dep, out / 'accepted-gui-inputs', shared, additional_files=pinned_spatial)
compiler=compiler_identity(os.environ.get('CC','/usr/bin/clang'))
# This copy is immutable accepted source. Builds affect only its ignored dependency outputs.
subprocess.run(['make','-C',str(dep/'vk_renderer'),'all','-B','SHADER_MODE=prebuilt','CC='+sys.executable+' '+str(root/'tools/shared_compile.py')+' --target '+str(dep/'vk_renderer/build/lib/libvkrenderer.a')+' -- '+os.environ.get('CC','/usr/bin/clang')],check=True,env={k:v for k,v in os.environ.items() if k not in ('MAKEFLAGS','MFLAGS','MAKELEVEL','MAKEOVERRIDES','CFLAGS','CPPFLAGS','LDFLAGS')})
archives=[dep/'vk_renderer/build/lib/libvkrenderer.a',dep/'vk_runtime/build/lib/libvkruntime.a'];assert all(s.is_file() for s in archives),'Build the accepted pinned dependencies before explicit reuse'
# Reconstruct only the two admitted immutable camera/pick modules, preserving all
# retained GUI inputs and their dependency outputs. No dirty shared source adoption.
spatial_inputs=out/'spatial-inputs'
for name in spatial_files:
    target = spatial_inputs/name
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes((dep / name).read_bytes())
sources=[*sorted((root/"src/softening_beam").glob("*.c")),*sorted((root/"src/material_experiments").glob("*.c")),*sorted((root/"src/plastic_frame").glob("*.c")),*[root/x for x in ['src/materials/profile.c', 'src/materials/beam_document.c', 'src/materials/beam_run.c', 'src/document/experiment_read.c']],*sorted((root/'src/scene_lab').glob('*.c')),*sorted((root/'src/scene_lab').glob('*.m')),*[root/'src/document'/x for x in ['model_json.c','json_fields.c','json_records.c','json_membrane.c','json_inertia.c','json_lexical.c']],shared/'core/core_units/src/core_units.c',*sorted((root/'src/beam_lab').glob('*.c')),*sorted((root/'src/beam_lab').glob('*.m')),*sorted((root/'src/beam_view').glob('*.c')),*sorted((root/'src/beam_view').glob('*.m')),*sorted((dep/'kit/kit_render/src').glob('*.c')),*sorted((dep/'kit/kit_ui/src').glob('*.c')),*[dep/f'core/{name}/src/{name}.c' for name in ['core_base','core_font','core_theme','core_viewport2d']],root/'src/inspection/snapshot.c',root/'src/ui/shell.c',root/'src/ui/controls.c',root/'src/viewport/view.c',root/'src/inspection/entities.c',root/'src/render/geometry.c',root/'src/results/fields.c',root/'src/results/study.c',root/'src/render/physical.c',root/'src/input/navigation.c',root/'src/desktop/reader_bridge.m',root/'src/desktop/async_process.c',root/'src/desktop/study_controller.c',root/'src/desktop/study_presentation.c',root/'src/desktop/study_proof.c',root/'src/desktop/display_state.c',root/'src/desktop/native_proof.c',root/'src/results/history.c',root/'src/render/history.c',root/'src/desktop/history_controls.c',root/'src/desktop/history_bridge.m',root/'src/desktop/main.m',*sorted((root/'src/spatial_view').glob('*.c')),*sorted((root/'src/spatial_view').glob('*.m')),*[spatial_inputs/f'core/{name}/src/{name}.c' for name in ['core_viewport3d','core_screen_pick']],shared/'shape/external/cjson/cJSON.c']
numerical=shared/'core/core_structural';numeric_out=out/'numerical';numeric_flags='-std=c11 -Wall -Wextra -Wpedantic -Werror -O2 -g'
if a.sanitize:numeric_flags+=' -O1 -fsanitize=address,undefined -fno-omit-frame-pointer'
subprocess.run(['make','-C',str(numerical),'build','-B','BUILD_DIR='+str(numeric_out),'CFLAGS='+numeric_flags,'CC='+sys.executable+' '+str(root/'tools/shared_compile.py')+' --target '+str(numeric_out/'libcore_structural.a')+' -- '+os.environ.get('CC','/usr/bin/clang'),'AR='+os.environ.get('AR','/usr/bin/ar')],check=True)
numeric_archive=numeric_out/'libcore_structural.a'
includes=[shared/'core/core_units/include',numerical.parent/'core_base/include',numerical/'include']+[spatial_inputs/f'core/{n}/include' for n in ['core_viewport3d','core_screen_pick']]+[dep/f'core/{n}/include' for n in ['core_base','core_font','core_theme','core_viewport2d']]+[dep/'kit/kit_render/include',dep/'kit/kit_ui/include',dep/'vk_renderer/include',dep/'vk_runtime/include',shared/'shape/external/cjson']
input_files=sources+[runtime_font,numeric_archive,numerical.parent/'core_base/src/core_base.c',numerical.parent/'core_base/include/core_base.h',numerical.parent/'core_base/VERSION',numeric_archive,numerical/'Makefile',numerical/'VERSION',numerical.parent/'core_units/VERSION',numerical.parent/'core_units/include/core_units.h',*sorted((numerical/'src').glob('*.[ch]')),*sorted((numerical/'include').glob('*.h'))]+list(spatial_inputs.rglob('*.h'))+list(spatial_inputs.rglob('VERSION'))+list((root/'tools').rglob('*.py'))+list((root/'src').rglob('*.h'))+archives
input_files += [s for s in dep.rglob('*') if s.is_file() and 'build' not in s.relative_to(dep).parts]
inputs={str(s.resolve()):hashlib.sha256(s.read_bytes()).hexdigest() for s in input_files}
record(inputs,shared_dependencies(out))
record(inputs,[root/'config/shared_adoption.json'])
flags=['-DSS_GUI_SOURCE_ROOT="'+str(root)+'"','-O2','-g','-Wall','-Wextra','-Werror','-Wno-deprecated-declarations','-Wno-deprecated-declarations','-DKIT_RENDER_ENABLE_VK_BACKEND=1','-DVK_USE_PLATFORM_METAL_EXT','-DSS_GUI_STATE_ROOT="'+str(state)+'"','-DSS_GUI_NATIVE="'+str(native)+'"','-DSS_GUI_STUDY="'+str(root/'tools/gui_study.py')+'"','-DSS_GUI_READER="'+str(root/'tools/structural_reader.py')+'"','-DSS_GUI_SPATIAL_READER=\"'+str(root/'tools/spatial_viewer.py')+'\"','-DSS_GUI_FONT="'+str(runtime_font)+'"',*['-I'+str(x) for x in includes]]
if a.sanitize:flags+=['-O1','-fsanitize=address,undefined','-fno-omit-frame-pointer']
flags+=subprocess.check_output([os.environ.get('PKG_CONFIG','pkg-config'),'--cflags','sdl2','SDL2_ttf','vulkan'],text=True).split();objects=[]
for i,source in enumerate(sources):
 obj=out/f'{i}.o';cmd=[os.environ.get('CC','/usr/bin/clang'),*flags,*(['-fobjc-arc'] if source.suffix=='.m' else ['-std=c11']),'-MD','-MP','-MF',str(obj.with_suffix('.d')),'-c',str(source),'-o',str(obj)];subprocess.run(cmd,check=True);objects.append(str(obj));record(inputs,observe(obj.with_suffix('.d')))
binary=out/'structural_sim_gui';candidate=out/'structural_sim_gui.candidate';libs=subprocess.check_output([os.environ.get('PKG_CONFIG','pkg-config'),'--libs','sdl2','SDL2_ttf','vulkan'],text=True).split();link_command=[os.environ.get('CC','/usr/bin/clang'),*(['-fsanitize=address,undefined'] if a.sanitize else []),*objects,str(numeric_archive),str(dep/'vk_renderer/build/lib/libvkrenderer.a'),str(dep/'vk_runtime/build/lib/libvkruntime.a'),*libs,'-framework','Cocoa','-framework','Metal','-framework','QuartzCore','-framework','CoreText','-framework','CoreGraphics','-lm','-o',str(candidate)];subprocess.run(link_command,check=True)
assert all(hashlib.sha256(Path(s).read_bytes()).hexdigest()==h for s,h in inputs.items()),'GUI input drift during build; rebuild from stable inputs'
linked_libraries=[Path(line.strip().split(' (',1)[0]) for line in subprocess.check_output(['otool','-L',str(candidate)],text=True).splitlines()[1:]]
record(inputs,[p for p in linked_libraries if p.is_file()])
assert compiler==compiler_identity(os.environ.get('CC','/usr/bin/clang')),'Compiler changed while building'
os.replace(candidate,binary)
(out/'gui_identity.json').write_text(json.dumps(dict(compiler_identity=compiler,link_command=link_command,numerical_archive=str(numeric_archive),profile='source',runtime_namespace='codework.structural_sim.source',log_namespace='structural_sim-source',compiler=subprocess.check_output([os.environ.get('CC','/usr/bin/clang'),'--version'],text=True).splitlines()[0],target=subprocess.check_output([os.environ.get('CC','/usr/bin/clang'),'-dumpmachine'],text=True).strip(),compile_flags=flags,source_root=str(root),base_commit=metadata['struct_release_commit'],binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),shared_commit=(dep/'accepted_shared_commit').read_text().strip(),inputs=inputs),indent=2)+'\n')
