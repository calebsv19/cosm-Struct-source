"""Instrument owned native inspection/playback translation units; null-render unit proof.
Pinned Vulkan/runtime archives remain unchanged inputs, not claimed instrumented.
"""
import argparse,hashlib,json,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--gui-dir',type=Path,required=True);p.add_argument('--workspace',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);root=Path(__file__).resolve().parents[1];record=json.loads((a.gui_dir/'gui_identity.json').read_bytes());sources=[]
for name in record['inputs']:
 if name.endswith(('.c','.m')):sources.append(Path(name))
 else:break
sources=[s for s in sources if s!=root/'src/desktop/main.m']+[root/'tests/history_playback_test.c'];flags=record['compile_flags']+['-O1','-fsanitize=address,undefined','-fno-omit-frame-pointer'];objects=[]
for i,source in enumerate(sources):
 obj=a.output/(str(i)+'.o');subprocess.run(['/usr/bin/clang',*flags,*(['-fobjc-arc'] if source.suffix=='.m' else ['-std=c11']),'-c',str(source),'-o',str(obj)],check=True);objects.append(str(obj))
libs=subprocess.check_output(['pkg-config','--libs','sdl2','SDL2_ttf','vulkan'],text=True).split();dep=root/'build/gui-inputs';binary=a.output/'playback_sanitized';subprocess.run(['/usr/bin/clang','-fsanitize=address,undefined',*objects,*([record['numerical_archive']] if 'numerical_archive' in record else []),str(dep/'vk_renderer/build/lib/libvkrenderer.a'),str(dep/'vk_runtime/build/lib/libvkruntime.a'),*libs,'-framework','Cocoa','-framework','Metal','-framework','QuartzCore','-framework','CoreText','-framework','CoreGraphics','-lm','-o',str(binary)],check=True)
rows=[]
for profile in ['frame','membrane','plate']:
 result=subprocess.run([str(binary),str(a.workspace/(profile+'-history.json'))],capture_output=True,text=True,check=True);assert '60 checks passed' in result.stdout;rows.append(dict(profile=profile,checks=60,status='pass'));(a.output/(profile+'.log')).write_text(result.stdout+result.stderr)
(a.output/'report.json').write_text(json.dumps(dict(status='pass',profiles=rows,compiler_flags=flags,binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),sources={str(s):hashlib.sha256(s.read_bytes()).hexdigest() for s in sources},scope='ASan/UBSan owned inspection/playback and null-render controls; pinned Vulkan/runtime archive internals not instrumented; actual window proof is separate strict build'),indent=2)+'\n');print('SS7 sanitized playback3 profiles /180 checks PASS')
