"""Run production input ownership checks against one fresh qualified GUI build."""
import argparse,hashlib,json,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--test-source',type=Path,default=Path('tests/ordinary_controls_test.c'));p.add_argument('--test-argument',action='append',default=[]);p.add_argument('--gui-build',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();r=Path(__file__).resolve().parents[1];gui=a.gui_build.resolve();out=a.output.resolve();out.mkdir(parents=True,exist_ok=True)
identity=json.loads((gui/'gui_identity.json').read_text());objects=sorted(gui.glob('[0-9]*.o'),key=lambda p:int(p.stem));sources=list(identity['inputs'])[:len(objects)];assert all(Path(s).suffix in ('.c','.m') for s in sources)
for name,sha in identity['inputs'].items():
 if Path(name).suffix in ('.c','.m','.h','.a'):assert hashlib.sha256(Path(name).read_bytes()).hexdigest()==sha,'Stale GUI compilation input: '+name
selected=[str(o) for s,o in zip(sources,objects) if not s.endswith('/src/desktop/main.m')];assert len(selected)==len(objects)-1
source=(r/a.test_source).resolve();assert source.is_relative_to(r/'tests') and source.suffix=='.c' and source.is_file();obj=out/(source.stem+'.o');subprocess.run(['/usr/bin/clang',*identity['compile_flags'],'-std=c11','-c',str(source),'-o',str(obj)],check=True)
dep=r/'build/gui-inputs';libs=subprocess.check_output(['pkg-config','--libs','sdl2','SDL2_ttf','vulkan'],text=True).split();binary=out/source.stem
subprocess.run(['/usr/bin/clang',*[f for f in identity['compile_flags'] if f.startswith('-fsanitize=')],str(obj),*selected,identity['numerical_archive'],str(dep/'vk_renderer/build/lib/libvkrenderer.a'),str(dep/'vk_runtime/build/lib/libvkruntime.a'),*libs,'-framework','Cocoa','-framework','Metal','-framework','QuartzCore','-framework','CoreText','-framework','CoreGraphics','-lm','-o',str(binary)],check=True)
result=subprocess.run([str(binary),*a.test_argument],capture_output=True,text=True,timeout=60);(out/'test.log').write_text(result.stdout+result.stderr);print(result.stdout+result.stderr);assert result.returncode==0
