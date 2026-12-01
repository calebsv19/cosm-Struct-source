"""Exact rational joins of stored observations, never interpolation."""
from fractions import Fraction
import math
import re
from ss4.contracts import require
from .assembly_contract import rational

def join(spec, traces):
    output = []
    for index, time in enumerate(spec['times']):
        value = rational(time); local = []
        for source in spec['sources']:
            trace = traces[source['id']]; scenario = trace['scenario']
            n, d = scenario['step_num'], scenario['step_den']
            require(type(n) is int and type(d) is int and n > 0 and d > 0, 'Positive native rational grid required')
            sample = value / Fraction(n, d)
            require(sample.denominator == 1 and 0 <= sample.numerator < len(trace['samples']) and sample.numerator <= 1000,
                    'Selected global time is not an exact stored sample in every source', 'unsupported')
            values = trace['samples'][sample.numerator][:len(source['cells'])]
            require(len(values) == len(source['cells']), 'Incomplete stored temperature row')
            for cell, text in zip(source['cells'], values):
                require(isinstance(text, str) and re.fullmatch(r'0x[0-9a-f]+(?:\.[0-9a-f]*)?p[+-]?[0-9]+', text), 'Native hexadecimal Kelvin required')
                t = float.fromhex(text)
                require(math.isfinite(t) and t >= 0 and cell['min_k'] <= t <= cell['max_k'], 'Stored Kelvin outside admission')
            local.append(dict(source_id=source['id'], sample=sample.numerator, **time))
        output.append(dict(case_index=index, **time, sources=local))
    return output
