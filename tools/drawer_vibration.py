#!/usr/bin/env python3
"""Author, validate, run and read held-position drawer vibration screens."""
import argparse
import json
from pathlib import Path
from drawer_vibration.document import reference,validate
from drawer_vibration.author import compile_dynamic
from drawer_vibration.run import run,read
from ss4.contracts import decode,encode,Refusal


def main():
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='command',required=True)
    a=sub.add_parser('author');a.add_argument('--output',type=Path,required=True)
    a=sub.add_parser('validate');a.add_argument('case',type=Path)
    a=sub.add_parser('run');a.add_argument('case',type=Path);a.add_argument('--binary',type=Path,required=True);a.add_argument('--output',type=Path,required=True)
    a=sub.add_parser('read');a.add_argument('output',type=Path)
    a=p.parse_args()
    try:
        if a.command=='author':
            d=validate(reference())
            with a.output.open('xb') as f:f.write(encode(d))
            r=dict(status='authored',path=str(a.output))
        elif a.command=='validate':
            d=validate(decode(a.case.read_bytes()))
            for c in d['static_study']['configurations']:compile_dynamic(d,c)
            r=dict(status='valid_description',native_admission='not_run')
        elif a.command=='run':r=run(a.case,a.binary,a.output)
        else:r=read(a.output)
        print(json.dumps(r,allow_nan=False));return 0
    except Refusal as e:r=dict(ok=False,error=e.json())
    except (OSError,ValueError,TypeError,KeyError) as e:r=dict(ok=False,error=dict(status='invalid_document_or_io',message=str(e)))
    print(json.dumps(r));return 2


if __name__=='__main__':raise SystemExit(main())
