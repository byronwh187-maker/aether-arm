"""Design review: which features earn their keep, and what each one costs. Run: python mk2/review/review.py"""
import pathlib, sys, yaml
D = yaml.safe_load((pathlib.Path(__file__).parent/'joint.yaml').read_text())
def rows(k, n):
    out = []
    for r in D[k]:
        c = [x.strip() for x in str(r).split(' | ')]
        assert len(c) == n, f'{k}: {len(c)} cells, want {n}: {r}'
        out.append(c)
    return out
REQ, PART, FEAT, STEP, MOVE = rows('requirements', 6), rows('parts', 7), rows('features', 7), rows('steps', 7), rows('moves', 11)
STEPC, ARM = rows('steps_c', 7), rows('arms', 8)
R, N = D['rates'], sum(D['volumes'])
def move_saving(m):
    p, t, l, a = map(float, m[2:6]); return -(p + t*R['turn'] + l*R['mill'] + a*R['assemble'])
def report():
    ids = {r[0] for r in REQ}; used = {p[5] for p in PART} | {f[2] for f in FEAT}; err = []
    for r in REQ:
        if r[1] != '-' and r[1] not in ids: err.append(f'{r[0]} has no parent')
        if r[2] != '0' and not r[5].startswith('V'): err.append(f'{r[0]} has no check')
        if r[2] == '2' and r[0] not in used and r[0] not in ('J3','J6','J12'): err.append(f'{r[0]} is met by no part or feature')
    for f in FEAT:
        if f[2] != '-' and f[2] not in ids: err.append(f'{f[0]}: {f[1]} names an unknown requirement')
    turn = sum(float(f[4]) for f in FEAT if f[3] == 'turn'); mill = sum(float(f[4]) for f in FEAT if f[3] == 'mill')
    asm = sum(float(s[2]) for s in STEP if s[0] != '7')
    ready = sum(float(s[2]) for s in STEP if s[0] != '7' and all(x == '1' for x in s[3:]))
    rc = sum(float(s[2]) for s in STEPC if all(x == '1' for x in s[3:])) / sum(float(s[2]) for s in STEPC)
    orphan = [f for f in FEAT if f[2] == '-']; merge = [p[1] for p in PART if p[4] == 'no']
    need = sum(p[4] != 'no' for p in PART)
    A = [m for m in MOVE if m[10].startswith('adopt')]; T = [m for m in MOVE if m[10] == 'trial']
    tot = lambda ms, i: sum(float(m[i]) for m in ms)
    out = dict(turn=turn, mill=mill, asm=asm, ready=ready/asm, ready_c=rc, asm_c=sum(float(s[2]) for s in STEPC), orphan_min=sum(float(f[4]) for f in orphan), orphans=[f'{f[0]}: {f[1]}' for f in orphan],
        merge=merge, need=need, dfa=3*need/(asm*60), adopt_save=sum(map(move_saving, A)), trial_save=sum(map(move_saving, T)),
        a_turn=tot(A,3), a_mill=tot(A,4), a_asm=tot(A,5), a_once=tot(A,6), a_eq=tot(A,7), t_turn=tot(T,3), t_mill=tot(T,4), t_asm=tot(T,5), t_once=tot(T,6), t_eq=tot(T,7), err=err)
    return out
if __name__ == '__main__':
    r = report()
    for k, v in r.items(): print(f'{k:12}', round(v, 3) if isinstance(v, float) else v)
    for m in MOVE:
        s = move_saving(m); once = float(m[6]) + float(m[7])
        print(f'{m[0]:4}{m[1][:48]:50}{s:8.2f}/joint  once {once:9,.0f}  five-year {s*N-once:10,.0f}  {m[10]}')
    sys.exit(bool(r['err']))
