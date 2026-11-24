#!/usr/bin/env python3
"""Convergence after a wrong initial pose: for each data/results/phase2/robust_* run, the time until the position
error drops below 0.1 m and stays there, and the ATE after that. Run from the workspace root."""
import numpy as np,sys,glob,os
gt=np.loadtxt('data/sim/three_floor_identical/s01/groundtruth.tum')
for d in sorted(glob.glob('data/results/phase2/robust_*')):
    if not os.path.exists(d+'/poses.tum'): continue
    e=np.loadtxt(d+'/poses.tum'); g=np.array([np.interp(e[:,0],gt[:,0],gt[:,i]) for i in (1,2,3)]).T
    err=np.linalg.norm(e[:,1:4]-g,axis=1); t=e[:,0]-e[0,0]
    ok=err<0.1
    # first time after which err stays <0.1
    bad=np.where(~ok)[0]
    k=0 if len(bad)==0 else bad[-1]+1
    first=np.argmax(ok) if ok.any() else None
    if k>=len(err): print(os.path.basename(d),'NOT converged; n',len(err),'final err',err[-1],'max',err.max()); continue
    print(os.path.basename(d),'n',len(err),'err0 %.3f'%err[0],'max %.3f'%err.max(),'first<0.1 at %.1fs'%t[first],'stays<0.1 from %.1fs'%t[k],'ATE after conv rmse %.3f max %.3f'%(np.sqrt((err[k:]**2).mean()),err[k:].max()))
