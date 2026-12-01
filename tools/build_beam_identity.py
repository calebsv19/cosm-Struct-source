"""Bind the standalone batch owner to the exact local source/archive inputs."""
import argparse,json,hashlib
from pathlib import Path
from compiler_identity import compiler_identity
p=argparse.ArgumentParser();p.add_argument('--build-dir',type=Path,required=True);p.add_argument('--shared-root',type=Path);a=p.parse_args();root=Path(__file__).resolve().parents[1];shared=a.shared_root.resolve() if a.shared_root else root.parents[1]/'shared';s=a.build_dir.resolve();sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
files=[*list((root/'src/beam_view').glob('*.c')),*list((root/'src/beam_view').glob('*.h')),root/'src/beam_history_cli/main.c',root/'src/inspection/snapshot.c',root/'src/inspection/snapshot.h',shared/'shape/external/cjson/cJSON.c',shared/'shape/external/cjson/cJSON.h',*list((shared/'core/core_structural/src').glob('*.[ch]')),*list((shared/'core/core_structural/include').glob('*.h')),shared/'core/core_structural/VERSION']
graph=json.loads((s/'bin/structural_sim_beam_history.inputs.json').read_text())
files += [Path(name) for name in graph['dependencies']] + [s/'beam-core/libcore_structural.a',Path(__file__)]
record=dict(compiler_identity=compiler_identity(graph['command'][0]),compile_command=graph['command'],binary_sha256=sha(s/'bin/structural_sim_beam_history'),inputs={str(f):sha(f) for f in sorted(files)})
(s/'beam_identity.json').write_text(json.dumps(record,indent=2)+'\n')
