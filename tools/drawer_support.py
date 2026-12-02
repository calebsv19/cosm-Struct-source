#!/usr/bin/env python3
"""Author/run/read independently verified static drawer support configurations."""
import argparse
import json
from pathlib import Path
from drawer.document import reference,validate
from drawer.author import compile_assembly
from drawer.run import run,read
from ss4.contracts import decode,digest,encode,require,Refusal


def main():
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='command',required=True)
    a=sub.add_parser('author');a.add_argument('--output',type=Path,required=True)
    a.add_argument('--from-study',type=Path,help='Start from an existing validated study')
    a.add_argument('--observation',type=Path,help='Save a source observation at contents load entry')
    a.add_argument('--payload',help='Intended contents ID for this observation')
    a=sub.add_parser('validate');a.add_argument('case',type=Path)
    a=sub.add_parser('run');a.add_argument('case',type=Path);a.add_argument('--binary',type=Path,required=True);a.add_argument('--output',type=Path,required=True)
    a=sub.add_parser('read');a.add_argument('output',type=Path)
    a.add_argument('--binary',type=Path,help='Also re-solve the recorded full and background models')
    a=sub.add_parser('trace-load',help='Trace one framed contents COM offset to the native support contribution')
    a.add_argument('case',type=Path);a.add_argument('--observation',type=Path,required=True)
    a.add_argument('--binary',type=Path,required=True)
    a=sub.add_parser('compare-loads',help='Check two observed load increments at each support across configurations')
    a.add_argument('output',type=Path)
    a.add_argument('--payloads',nargs=2,required=True)
    a.add_argument('--binary',type=Path,required=True)
    a=p.parse_args()
    try:
        if a.command=='compare-loads':
            from drawer.paired_loads import compare_loads
            result=compare_loads(a.output,a.payloads,a.binary)
            print(json.dumps(result,allow_nan=False))
            return {'agrees':0,'different':1,'unknown':2}[result['status']]
        if a.command=='trace-load':
            from drawer.load_trace import trace
            result,code=trace(a.case,a.observation,a.binary)
            print(json.dumps(result,allow_nan=False));return code
        if a.command=='author':
            from drawer.observations import enter
            original=a.from_study.read_bytes() if a.from_study else encode(reference())
            d=validate(decode(original))
            require(bool(a.observation)==bool(a.payload),'Supply both --observation and --payload at load entry')
            if a.observation:
                enter(d,digest(original),a.payload,a.observation.read_bytes())
            encoded=encode(d)
            decode(encoded)  # Ensure the saved study can be reopened within the normal input bound.
            with a.output.open('xb') as f:f.write(encoded)
            result=dict(status='authored',path=str(a.output))
        elif a.command=='validate':
            d=validate(decode(a.case.read_bytes()))
            for c in d['configurations']:compile_assembly(d,c)
            result=dict(status='valid_description',configurations=len(d['configurations']),native_admission='not_run')
        elif a.command=='run':result=run(a.case,a.binary,a.output)
        else:result=read(a.output,a.binary)
        print(json.dumps(result,allow_nan=False));return 0
    except Refusal as e:result=dict(ok=False,error=e.json())
    except (OSError,ValueError,KeyError,TypeError) as e:result=dict(ok=False,error=dict(status='invalid_document_or_io',message=str(e)))
    print(json.dumps(result));return 2


if __name__=='__main__':raise SystemExit(main())
