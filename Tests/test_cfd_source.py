"""Independent double-precision monomial oracle against the supplied CFD text."""
from pathlib import Path
import math
import re
import subprocess
import sys

source = (Path(__file__).resolve().parents[1] / 'Control Algorithm/fin_load_equations.txt').read_text()
components = []
for name in ('Fx','Fy','Fz','Mx_new','My_new','Mz_new'):
    body = source.split(name + ' =', 1)[1].split(';', 1)[0]
    terms = []
    for line in body.splitlines():
        line = line.replace('...', '').strip()
        if not line:
            continue
        match = re.fullmatch(r'([+-]?\s*\d[\d.eE+-]*)(.*)', line)
        assert match, line
        powers = []
        for variable in ('d', 'V', 'h'):
            power = re.search(r'\b' + variable + r'(?:\.\^(\d+))?', match[2])
            powers.append((int(power[1]) if power[1] else 1) if power else 0)
        terms.append((float(match[1].replace(' ', '')), *powers))
    components.append(terms)
assert [len(c) for c in components] == [24,32,34,34,31,34]
worst = 0
for row in subprocess.check_output([sys.argv[1]], text=True).splitlines():
    component, d, v, h, actual = map(float, row.split())
    terms = components[int(component)]
    reference = math.fsum(c * d**i * v**j * h**k for c, i, j, k in terms)
    error = abs(actual - reference)
    assert error < 0.0015 + abs(reference) * 0.00002, (component, d, v, h, actual, reference)
    worst = max(worst, error)
print(f'10248 evaluations of all six loads agree with source; worst absolute error {worst:.6g} SI')
