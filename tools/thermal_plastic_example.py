#!/usr/bin/env python3
"""Author demonstrators with real native Thermal output in an empty workspace."""
import argparse,json
from pathlib import Path
from ss9.plastic_examples import create
p=argparse.ArgumentParser();p.add_argument('--workspace',type=Path,required=True);p.add_argument('--thermal-native',type=Path,required=True);a=p.parse_args();trace=create(a.workspace,a.thermal_native);print(json.dumps(dict(status='created',engine=trace['engine'],samples=len(trace['samples']),demonstrators=['free','restrained','loaded','elastic'])))
