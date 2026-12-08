import csv, sys, numpy as np
from scipy.spatial.transform import Rotation

def load(p):
    rows=list(csv.DictReader(open(p)))
    for r in rows:
        r['t']=float(r['t_s'])
        r['R']=np.array([[float(r[f'eu_r{i}{j}']) for j in range(3)] for i in range(3)])
    return rows
def ang(A,B):
    c=(np.trace(A.T@B)-1)/2; return np.degrees(np.arccos(max(-1,min(1,c))))
def first(rows,s):
    for r in rows:
        if r['state']==s: return r
def last(rows,s):
    o=None
    for r in rows:
        if r['state']==s: o=r
    return o
def at(rows,s,dt):
    t0=first(rows,s)['t']
    best=None
    for r in rows:
        if r['state']==s and r['t']<=t0+dt: best=r
    return best
for p in sys.argv[1:]:
    rows=load(p); print("====",p)
    sa=first(rows,'SLIDE_ADJUST'); pe=last(rows,'P_EXECUTING'); pa0=first(rows,'P_ADJUST')
    pa1=at(rows,'P_ADJUST',1.0); q=first(rows,'Q_MANUAL_ADJUST')
    print(f" timings: slide_adj@{sa['t']:.2f} p_exec_end@{pe['t']:.2f} p_adj@{pa0['t']:.2f} (+1s @{pa1['t']:.2f}) q@{q['t']:.2f}")
    print(f" slide->P_exec_end  = {ang(sa['R'],pe['R']):.2f}   (target 90)")
    print(f" slide->P_adj_entry = {ang(sa['R'],pa0['R']):.2f}")
    print(f" slide->P_adj+1s    = {ang(sa['R'],pa1['R']):.2f}")
    print(f" P_exec_end->P_adj+1s = {ang(pe['R'],pa1['R']):.2f}")
    print(f" x_axis flip(slide->P_exec_end) = {np.degrees(np.arccos(np.clip(sa['R'][:,0]@pe['R'][:,0],-1,1))):.2f}")
    print(f" x_axis flip(slide->P_adj+1s)   = {np.degrees(np.arccos(np.clip(sa['R'][:,0]@pa1['R'][:,0],-1,1))):.2f}")
    print(f" slide x={np.round(sa['R'][:,0],3)} z={np.round(sa['R'][:,2],3)}")
    print(f" pe    x={np.round(pe['R'][:,0],3)} z={np.round(pe['R'][:,2],3)}")
    print(f" pa1   x={np.round(pa1['R'][:,0],3)} z={np.round(pa1['R'][:,2],3)}")
    print(f" READY->slide = {ang(first(rows,'READY_TO_EXCHANGE')['R'],sa['R']):.2f}")
    # slide height / P height
    print(f" eu_z: ready={float(first(rows,'READY_TO_EXCHANGE')['eu_z']):.4f} slide={float(sa['eu_z']):.4f} pe={float(pe['eu_z']):.4f} q={float(q['eu_z']):.4f}")
    print(f" eu_xyz slide={np.round([float(sa[k]) for k in ('eu_x','eu_y','eu_z')],4)} pe={np.round([float(pe[k]) for k in ('eu_x','eu_y','eu_z')],4)} q={np.round([float(q[k]) for k in ('eu_x','eu_y','eu_z')],4)}")
