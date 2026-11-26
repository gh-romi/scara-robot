"""Split a STEP assembly into one STEP file per part instance (geometry in the part's own
coordinates) + a CSV with each instance's placement in assembly coordinates.
Usage: python -I step_split.py assembly.stp out_dir"""
import re, sys, os, math
from collections import defaultdict

src_path, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
src = open(src_path, encoding='latin-1').read()
header = src[:src.index('DATA;')]
data = src[src.index('DATA;'):]
ents = {}
for m in re.finditer(r'#(\d+)\s*=\s*(.*?);\s*(?=#\d+\s*=|ENDSEC)', data, re.S):
    ents[int(m.group(1))] = m.group(2).strip()

def typ(e):
    s = ents[e]
    return 'COMPLEX' if s.startswith('(') else s[:s.index('(')].strip()
def refs(e):
    return [int(x) for x in re.findall(r'#(\d+)', ents[e])]
def args(e):
    s = ents[e]; return s[s.index('(') + 1:s.rindex(')')]
def vec(e):
    nums = re.findall(r'[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?', args(e).split('(', 1)[1])
    return [float(x) for x in nums[:3]]
def placement(e):
    r = refs(e)
    o = vec(r[0]); z = vec(r[1]) if len(r) > 1 else [0, 0, 1]; x = vec(r[2]) if len(r) > 2 else [1, 0, 0]
    nz = math.sqrt(sum(a * a for a in z)); z = [a / nz for a in z]
    d = sum(a * b for a, b in zip(x, z)); x = [a - d * b for a, b in zip(x, z)]
    nx = math.sqrt(sum(a * a for a in x)); x = [a / nx for a in x]
    y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]]
    return [[x[0], y[0], z[0], o[0]], [x[1], y[1], z[1], o[1]], [x[2], y[2], z[2], o[2]], [0, 0, 0, 1]]
def mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]
def inv(T):
    R = [[T[j][i] for j in range(3)] for i in range(3)]
    t = [-sum(R[i][k] * T[k][3] for k in range(3)) for i in range(3)]
    return [R[0] + [t[0]], R[1] + [t[1]], R[2] + [t[2]], [0, 0, 0, 1]]

pd_name = {}
for e in ents:
    if typ(e) == 'PRODUCT_DEFINITION':
        prod = refs(refs(e)[0])[0]
        pd_name[e] = re.match(r"\s*'([^']*)'", args(prod)).group(1)
pds_of = {e: refs(e)[0] for e in ents if typ(e) == 'PRODUCT_DEFINITION_SHAPE'}
sdr_of = {}
for e in ents:
    if typ(e) == 'SHAPE_DEFINITION_REPRESENTATION':
        d = pds_of.get(refs(e)[0])
        if d in pd_name: sdr_of[d] = e
# relationships (shape rep <-> brep rep) without transformation
srr = defaultdict(list)
for e in ents:
    s = ents[e]
    if (typ(e) == 'SHAPE_REPRESENTATION_RELATIONSHIP') or (s.startswith('(') and 'REPRESENTATION_RELATIONSHIP' in s and 'TRANSFORMATION' not in s):
        for r in refs(e): srr[r].append(e)

def closure(start):
    seen, stack = set(), list(start)
    while stack:
        e = stack.pop()
        if e in seen or e not in ents: continue
        seen.add(e)
        stack.extend(refs(e))
    return seen

def part_entities(d):
    sdr = sdr_of[d]
    rep = refs(sdr)[1]
    seeds = [sdr] + srr.get(rep, [])
    S = closure(seeds)
    # keep styled items (colours) that point into this geometry
    return S

# assembly transforms
nauo_T = {}
for e in ents:
    if typ(e) == 'CONTEXT_DEPENDENT_SHAPE_REPRESENTATION':
        rr, pds = refs(e)[:2]
        nauo = pds_of.get(pds)
        if nauo is None: continue
        m = re.search(r'REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION\s*\(\s*#(\d+)', ents[rr])
        if not m: continue
        a1, a2 = refs(int(m.group(1)))[:2]
        nauo_T[nauo] = mul(inv(placement(a1)), placement(a2))
children = defaultdict(list)
for e in ents:
    if typ(e) == 'NEXT_ASSEMBLY_USAGE_OCCURRENCE':
        r = refs(e); children[r[0]].append((r[1], nauo_T.get(e)))
roots = [d for d in pd_name if not any(d == c[0] for ch in children.values() for c in ch)]

rows, count = [], defaultdict(int)
def safe(n):
    n = n.replace('\\X\\E1', 'a')
    return re.sub(r'[^A-Za-z0-9_]+', '_', n).strip('_')[:40]
def walk(d, T):
    if children.get(d):
        for c, Tc in children[d]:
            walk(c, mul(T, Tc) if Tc else T)
        return
    if d not in sdr_of: return
    name = safe(pd_name[d]); count[name] += 1
    inst = '%s_%d' % (name, count[name])
    fn = inst + '.step'
    S = part_entities(d)
    body = ''.join('#%d=%s;\n' % (e, ents[e]) for e in sorted(S))
    with open(os.path.join(out, fn), 'w', encoding='latin-1') as f:
        f.write(header + 'DATA;\n' + body + 'ENDSEC;\nEND-ISO-10303-21;\n')
    rows.append([inst, fn] + [T[i][j] for i in range(3) for j in range(4)])
for r in roots:
    I = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    walk(r, I)
with open(os.path.join(out, 'parts.csv'), 'w') as f:
    f.write('instance,file,R11,R12,R13,tx,R21,R22,R23,ty,R31,R32,R33,tz\n')
    for r in rows:
        f.write(','.join([r[0], r[1]] + ['%.6f' % v for v in r[2:]]) + '\n')
print('%d part instances written to %s' % (len(rows), out))
for r in rows: print('  %-40s t=(%.1f %.1f %.1f)' % (r[0], r[5], r[9], r[13]))
