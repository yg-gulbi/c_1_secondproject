import csv, sys, os, time
from concurrent.futures import ProcessPoolExecutor
sys.path.insert(0, '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten')
from paving_flatten import evaluate as e
D = os.path.expanduser('~/cobot2_ws/log/flatten_f4_20261223_213818_gripper/')
def go(j): return e.one(j)[0]
if __name__ == '__main__':
    print(time.strftime('%F %T')); jobs, old = [], []
    for d, kw in (('f4_2', dict(dig=[1.5, 1.5], repose=[32.0, 32.0], rescan=False)), ('f4_5', dict(dig=[0.5, 2.5], repose=[26.0, 38.0], rescan=True))):
        rows = [r for r in csv.DictReader(open(D + d + '/result.csv')) if r['mode'] == 'full'][:6]
        for r in rows: old.append((d, r)); jobs.append(('full', int(r['seed']), [19.0, 27.0], kw['dig'], kw['repose'], kw['rescan']))
    with ProcessPoolExecutor(6) as ex: new = list(ex.map(go, jobs))
    bad = 0
    for (d, r), n in zip(old, new):
        diff = {k: (r[k], n[k]) for k in ('flat', 'strokes', 'ok_after', 'rmse_after', 'worst_after', 'fitted_dig', 'lowest_blade') if k in r and str(n[k]) != r[k] and abs(float(r[k] == 'True' if k == 'flat' else r[k]) - float(n[k])) > 1e-9}
        bad += bool(diff); print(d, r['seed'], '같음' if not diff else f'다름 {diff}')
    print('다른 지형', bad, '/', len(new))
