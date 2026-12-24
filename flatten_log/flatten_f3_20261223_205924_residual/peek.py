import os, sys; sys.path.insert(0, os.path.dirname(__file__))
from load import *
for a, b, c in TRIPLES:
    A, C = scan(a), scan(c); s, n, cmd = strokes(b); same = sorted(set(A) & set(C))
    tcp = re.search(r"tool/tcp ok: (.*)", open(R + b + '_s04_drag/events.log').read()); st = [v[1] for v in list(A.values()) + list(C.values())]
    print(a, '점', len(A), len(C), '공통', len(same), '| 쓸기', len(s), '/', n, '|', tcp[1] if tcp else '-', '| 멈춘 이유', {k: st.count(k) for k in set(st)}); print('   ', s[:12])
