import csv, glob, os, numpy as np, sys
p = sorted(glob.glob('/workspace/RM/sim2027/logs/task_A_L3_*.csv'), key=os.path.getmtime)[-1]
rows = list(csv.DictReader(open(p)))
print("csv", p)
def R(r): return np.array([[float(r[f'eu_r{i}{j}']) for j in range(3)] for i in range(3)])
def ang(Ra,Rb):
    c=(np.trace(Ra.T@Rb)-1)/2; return np.degrees(np.arccos(max(-1,min(1,c))))
seen={}
for i,r in enumerate(rows):
    s=r['state']
    if s not in seen: seen[s]=i
for s,i in seen.items():
    r=rows[i]
    print(f"{s:20s} t={float(r['t_s']):6.2f} slide={float(r['slide_m']):.4f} p={float(r['p_rad']):.3f} q={float(r['q_rad']):.3f} eu_z={float(r['eu_z']):.3f}")
    print(np.round(R(r),3))
i0=seen.get('READY_TO_EXCHANGE')
if i0 is not None:
    R0=R(rows[i0]); print("\nangle vs first READY row:")
    for s,i in seen.items():
        if i>=i0: print(f"  {s:20s} t={float(rows[i]['t_s']):6.2f} slide={float(rows[i]['slide_m']):.4f} ang={ang(R0,R(rows[i])):6.2f}")
