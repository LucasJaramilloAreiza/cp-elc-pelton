"""Export test vectors (Python reference) for firmware/test_core.cpp."""
import sys, numpy as np
sys.path.insert(0, '../sim')
from controller import FastELC, PIParams
import thermal_twin as TT
rng = np.random.default_rng(5)
f = 60 + np.cumsum(rng.normal(0, 0.05, 5000)) * 0.1 + rng.normal(0, 0.3, 5000)
pi = FastELC(PIParams())
codes = [pi.step(x, 1 / x) for x in f]
np.savetxt('tv_pi.csv', np.c_[f, codes], delimiter=',', fmt=['%.6f', '%d'])
log = []
tr, m = TT.run(days=30, log=log)
L = np.array(log)
np.savetxt('tv_ekf_in.csv', L, delimiter=',', fmt='%.6f')
np.savetxt('tv_ekf_out.csv', tr[:, [0, 3, 4]], delimiter=',', fmt='%.6f')   # day, Tw_hat, Rha_hat every 10 steps
print('vectors written', L.shape, tr.shape)
