#!/usr/bin/env python3
"""Summarise IPC's own per-step timing log (IPC/config/time_consuming.csv: mapping, replan, sfc, mpc, df in ms)."""
import sys
import numpy as np

rows = []
for line in open(sys.argv[1]).read().splitlines()[1:]:
    v = [x.strip() for x in line.split(',') if x.strip()]
    if len(v) >= 5:
        try:
            rows.append([float(x) for x in v[:5]])
        except ValueError:
            pass
a = np.array(rows)
label = sys.argv[2] if len(sys.argv) > 2 else ''
if a.size == 0:
    print('[time] %s no samples' % label); sys.exit(0)
# the first rows (before odometry/first plan) are idle; keep control steps only
mpc = a[:, 3]; plan = a[:, 1] + a[:, 2]; total = a[:, 1] + a[:, 2] + a[:, 3] + a[:, 4]
print('[time] %s steps=%d  MPC solve mean=%.2f ms median=%.2f p95=%.2f max=%.2f | replan+SFC mean=%.2f ms | '
      'total(replan+sfc+mpc+df) mean=%.2f ms p95=%.2f max=%.2f | mapping(pc cb) mean=%.2f ms'
      % (label, len(a), mpc.mean(), np.median(mpc), np.percentile(mpc, 95), mpc.max(), plan.mean(),
         total.mean(), np.percentile(total, 95), total.max(), a[:, 0].mean()))
