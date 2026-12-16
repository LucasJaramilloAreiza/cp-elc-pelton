"""Re-run only the DSM daily cases and merge them into results.json."""
import json, multiprocessing as mp, numpy as np
from simulate import daily
CASES = [('dsm_q1.0', ('dsm', 1.0), {}), ('dsm_q0.6', ('dsm', 0.6), {}),
         ('dsm_q0.6_window', ('dsm', 0.6), dict(mill_window=(10.0, 16.0))),
         ('dsm_q1.0_pfc', ('dsm', 1.0), dict(pfc=0.95)), ('dsm_q0.6_pfc', ('dsm', 0.6), dict(pfc=0.95))]
if __name__ == '__main__':
    with mp.Pool(4) as pool:
        outs = pool.starmap(daily, [a for _, a, _ in CASES]) if False else \
            [r.get() for r in [pool.apply_async(daily, a, k) for _, a, k in CASES]]
    res = json.load(open('results.json'))
    for (key, _, _), (r, tr) in zip(CASES, outs):
        res[key] = r; np.save(f'trace_{key}.npy', tr)
    json.dump(res, open('results.json', 'w'), indent=1, default=str)
    print('ok')
