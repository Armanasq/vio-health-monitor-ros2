"""Task 4 figure: position error over predicted sigma (rho_p) per degrading test event,
with and without the fault, from task4/results/event_table_t4.csv. Output: figs/task4_rho_p.png"""
import numpy as np, pandas as pd, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
d = pd.read_csv("task4/results/event_table_t4.csv")
d = d[(d.set == "test") & d.degrading & d.align_ok]  # the 69 events behind the pooled rho_p in REPORT_TASK4.md
rng = np.random.default_rng(0)
fig, ax = plt.subplots(figsize=(5.2, 4))
for x, col, c, lab in [(0, "rho_p_c", "#1e8449", "same window, fault-free run"), (1, "rho_p", "#c0392b", "injected run, degrading event")]:
    v = d[col].dropna().values
    ax.scatter(x + rng.uniform(-.18, .18, len(v)), v, s=14, alpha=.6, color=c, lw=0)
    m = np.median(v)
    ax.hlines(m, x - .3, x + .3, color="k", lw=2)
    ax.text(x + .33, m, f"median {m:.2f}", va="center", fontsize=9)
ax.axhline(1, color="grey", ls="--", lw=1)
ax.set_yscale("log"); ax.set_xlim(-.5, 1.9); ax.set_xticks([0, 1])
ax.set_xticklabels(["fault-free", "degrading"])
ax.set_ylabel(r"position error / predicted $\sigma$  ($\rho_p$, dimensionless)")
ax.set_title(f"{len(d)} degrading events, MH_01-05 test set", fontsize=10)
fig.tight_layout(); fig.savefig("figs/task4_rho_p.png", dpi=160)
print(len(d), d.rho_p.median(), d.rho_p_c.median())
