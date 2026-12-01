"""Export the Structural review's declared transport boundary and strict compiler receipt."""
import json
import os
from pathlib import Path
import subprocess

from ss4.contracts import digest, encode, identifier, require

DATA = Path(__file__).with_name('wrench_contract')


def export(review, record_sha, compiler, include, folder):
    rec = review['record']
    frame = 'frame.review.' + identifier(rec['frame']['id'])
    reference = 'point.node.' + identifier(rec['moment_reference'])
    point = 'point.node.' + identifier(rec['application_point'])
    compiler, include, folder = compiler.resolve(), include.resolve(), folder.absolute()
    header = include/'fisics/extensions.h'
    identities = dict(compiler_sha256=digest(compiler.read_bytes()), header_sha256=digest(header.read_bytes()))
    folder.mkdir(exist_ok=False)
    policy = json.loads((DATA/'policy.json').read_bytes())
    context = policy['frame_contexts'][0]['id']
    policy['reference_points'] = [dict(id=p, context_id=context) for p in ('point.world_zero',reference,point)]
    policy['frames'] = [dict(id=frame, context_id=context, dimension=3, origin_point='point.world_zero',
                             affine_origin=None, convention='cartesian_orthonormal_right_handed')]
    (folder/'catalog.json').write_bytes((DATA/'catalog.json').read_bytes())
    (folder/'policy.json').write_bytes(encode(policy))
    binding = dict(record_sha256=record_sha, record=rec, conversion='review_wrench_record.project(rows, world_vector)',
                   world_arm_m=review['world_arm_m'], review_arm_m=review['review_arm_m'],
                   world_force_n=review['native_comparison']['solves'][0]['applied_force_n'],
                   review_force_n=review['review_force_n'])
    (folder/'binding.json').write_bytes(encode(binding))
    source = f'''/* Structural conversion evidence: binding.json SHA256 {digest(encode(binding))} */
#include <fisics/extensions.h>
typedef struct {{ double x, y, z; }} Vec;
#define POLAR FISICS_REPRESENTATION("rep.record.double.r1.n3.polar")
#define AXIAL FISICS_REPRESENTATION("rep.record.double.r1.n3.axial")
#define FRAME FISICS_FRAME("{frame}")
#define ARM FISICS_DIM(length) FISICS_QUANTITY_KIND("quantity.displacement") POLAR FRAME FISICS_BETWEEN_POINTS("{reference}","{point}")
#define FORCE FISICS_DIM(force) FISICS_QUANTITY_KIND("quantity.force") POLAR FRAME FISICS_APPLIED_AT("{point}")
#define TORQUE FISICS_DIM(energy) FISICS_QUANTITY_KIND("quantity.torque") AXIAL FRAME FISICS_MOMENT_REFERENCE("{reference}")
Vec transport(Vec arm ARM, Vec force FORCE) TORQUE FISICS_PHYSICAL_OPERATION("helper.cross.double.n3");
Vec check(Vec arm ARM, Vec load FORCE) TORQUE {{
    Vec force FORCE = load;
    return transport(arm, force);
}}
'''
    (folder/'witness.c').write_text(source)
    args = [str(compiler), '--overlay=physics-semantics', '--physical-semantics-policy', 'policy.json',
            '-I'+str(include), '--physical-semantics-function', 'check', '--physical-semantics-strict',
            '--physical-semantics-allow-declared-boundaries','--emit-physical-semantics-json','static.json','witness.c']
    env = dict(os.environ, TMPDIR=str(folder), FISICS_MAX_PROCS='1')
    for key in ('FISICS_OVERLAY','DISABLE_CODEGEN','C_INCLUDE_PATH','CPATH'):
        env.pop(key,None)
    result = subprocess.run(args,cwd=folder,env=env,capture_output=True,timeout=30)
    (folder/'compiler.log').write_bytes(result.stdout+result.stderr)
    selection = json.loads((folder/'static.json').read_bytes())['selection']
    require(selection['function']=='check' and selection['strict'] and selection['enumeration_complete']
            and selection['required']>0 and selection['required']==sum(selection[k] for k in ('checked','permitted_trust','blocked'))
            and result.returncode==(0 if selection['accepted'] else 1), 'Incomplete compiler verdict')
    files = ('binding.json','witness.c','catalog.json','policy.json','static.json')
    return dict(status='accepted' if selection['accepted'] else 'rejected', selection=selection,
                command=args, directory=str(folder), artifacts={f:digest((folder/f).read_bytes()) for f in files}, **identities)
