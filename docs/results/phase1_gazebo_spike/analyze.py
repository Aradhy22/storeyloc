import csv, math, statistics as st
r=list(csv.DictReader(open('ride.csv')))
D={k:[(float(x['t_sim']),float(x['value']),float(x['cmd'])) for x in r if x['src']==k] for k in ('gt_z','p','imu_az')}
for k,v in D.items():
    ts=[a[0] for a in v]; print(k,'n=',len(v),'rate Hz=%.2f'%((len(v)-1)/(ts[-1]-ts[0])))
def win(k,lo,hi): return [a for a in D[k] if lo<=a[2]*0+a[0]<=hi]
t0=D['gt_z'][0][0]
# rest-phase windows by command: cmd==0 before ramp, cmd==3.5 plateau
def sel(k,cond): return [a[1] for a in D[k] if cond(a)]
# bottom rest (first 8 s), top rest, final rest
tr=lambda lo,hi:(lambda a: lo<=a[0]-t0<=hi)
for nm,k in (('bottom_rest',tr(2,9)),('top_rest',tr(10+12+3,10+12+9)),('final_rest',tr(10+12+10+12+3,10+12+10+12+9))):
    z=sel('gt_z',k); p=sel('p',k); a=sel('imu_az',k)
    print(nm,'GTz mean %.4f std %.5f | p mean %.3f std %.3f (n=%d) | imu_az mean %.4f std %.4f'%(st.mean(z),st.pstdev(z),st.mean(p),st.stdev(p),len(p),st.mean(a),st.stdev(a)))
def alt(p,p0=101325.0): return 44330.0*(1-(p/p0)**(1/5.255))
def hyps(p,p0,T=288.15): return (287.05*T/9.80665)*math.log(p0/p)
pb=st.mean(sel('p',tr(2,9))); pt=st.mean(sel('p',tr(25,31)))
zb=st.mean(sel('gt_z',tr(2,9))); zt=st.mean(sel('gt_z',tr(25,31)))
print('pb %.3f pt %.3f dP %.3f'%(pb,pt,pb-pt))
print('GT dz %.4f ; std-atm dh %.4f ; hypsometric(T=288.15) dh %.4f'%(zt-zb,alt(pt)-alt(pb),hyps(pt,pb)))
print('final-vs-initial GT z diff %.4f'%(st.mean(sel('gt_z',tr(47,53)))-zb))
# smoothness: GT z vs cmd, max step, jerk
g=D['gt_z']; dz=[g[i+1][1]-g[i][1] for i in range(len(g)-1)]
print('GT z min %.4f max %.4f'%(min(a[1] for a in g),max(a[1] for a in g)))
# velocity from 0.5s differences; accel from gt
import numpy as np
t=np.array([a[0] for a in g]); z=np.array([a[1] for a in g])
# tracking error z-0.15 vs cmd
err=[(a[1]-0.15)-a[2] for a in g]; print('tracking err (z-0.15-cmd): min %.4f max %.4f'%(min(err),max(err)))
# velocity smoothness: resample 50Hz, 0.2s-diff velocity, residual noise of vel
tt=np.arange(t[0],t[-1],0.02); zz=np.interp(tt,t,z); v=np.gradient(zz,0.02); acc=np.gradient(np.convolve(v,np.ones(25)/25,'same'),0.02)
print('peak |v| %.3f m/s'%np.abs(v).max())
# high-frequency jitter of z: residual after 0.5s moving average
ma=np.convolve(zz,np.ones(25)/25,'same'); res=(zz-ma)[25:-25]; print('z jitter (resid from 0.5s MA) std %.6f max %.6f m'%(res.std(),np.abs(res).max()))
# imu
ti=np.array([a[0] for a in D['imu_az']]); ai=np.array([a[1] for a in D['imu_az']])
for nm,lo,hi in (('rest',2,9),('up_accel',10,16),('up_decel',16,22),('top_rest',25,31),('down_accel',32,38),('down_decel',38,44),('final',48,56)):
    m=(ti-t0>=lo)&(ti-t0<=hi); print('imu_az %s [%d-%ds]: mean %.4f min %.4f max %.4f'%(nm,lo,hi,ai[m].mean(),ai[m].min(),ai[m].max()))
# GT acceleration comparison: smooth az
m=(ti-t0>=0)
ai_s=np.convolve(ai,np.ones(40)/40,'same')
tu=np.interp(ti,tt,np.gradient(np.convolve(np.gradient(ma,0.02),np.ones(25)/25,'same'),0.02))
print('corr(imu_az-9.8smoothed, GT accel) =%.3f'%np.corrcoef((ai_s-ai_s[ti-t0<8].mean())[100:-100],tu[100:-100])[0,1])
print('peak up-accel from imu smoothed: +%.3f / %.3f m/s2 (relative to rest)'%((ai_s-ai_s[ti-t0<8].mean()).max(),(ai_s-ai_s[ti-t0<8].mean()).min()))
