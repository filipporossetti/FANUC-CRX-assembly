"""Fit the external camera calibration: table holes (data/extcam/holes_ext.npy, detected on calib_empty.png)
matched to the 16 x 9 hole grid, whose robot XY comes from the 5-touch grid fit (data/extcam/gridM.npy).
Anchors (row i from the near edge, column j from the left) were checked with the robot pointing at holes (1,1) and (1,7)."""
import cv2, numpy as np, json, sys
pts=np.load('data/extcam/holes_ext.npy')[:,:2]
M=np.load('data/extcam/gridM.npy')
s=1.5
anch={(0,0):(35,631),(0,8):(933,670),(14,0):(226,48),(15,8):(764,29)}
src=np.array(list(anch),float); dst=np.array(list(anch.values()),float)*s
H=cv2.getPerspectiveTransform(src.astype(np.float32),dst.astype(np.float32))
IJ=np.array([[i,j] for i in range(16) for j in range(9)],float)
def P3(A):
    a=A[:,0]/15; b=A[:,1]/8
    return np.c_[np.ones(len(A)),a,b,a*a,a*b,b*b,a**3,a*a*b,a*b*b,b**3]
pr=cv2.perspectiveTransform(IJ[None].astype(np.float32),H)[0]
for thr in [35,25,20,18,18,18]:
    match=[]; used=set()
    for k,p in enumerate(pr):
        d=np.linalg.norm(pts-p,axis=1); m=int(d.argmin())
        if d[m]<thr and m not in used: match.append((k,m)); used.add(m)
    A=IJ[[k for k,_ in match]]; B=pts[[m for _,m in match]]
    Hh,_=cv2.findHomography(A.astype(np.float32),B.astype(np.float32))
    base=lambda X: cv2.perspectiveTransform(X[None].astype(np.float32),Hh)[0]
    C,*_=np.linalg.lstsq(P3(A),B-base(A),rcond=None)
    pr=base(IJ)+P3(IJ)@C
R=np.c_[A,np.ones(len(A))]@M
def terms(P):
    u=(P[:,0]-960)/960; v=(P[:,1]-540)/540
    return np.c_[np.ones(len(P)),u,v,u*u,u*v,v*v,u**3,u*u*v,u*v*v,v**3]
keep=np.ones(len(B),bool)
for it in range(4):
    Hp,_=cv2.findHomography(B[keep].astype(np.float32),R[keep].astype(np.float32))
    r0=cv2.perspectiveTransform(B[None].astype(np.float32),Hp)[0]
    T=terms(B); Cr,*_=np.linalg.lstsq(T[keep],(R-r0)[keep],rcond=None)
    e=np.linalg.norm(r0+T@Cr-R,axis=1)
    keep=e<max(4.0,3*np.median(e[keep]))
    print('fit',it,'used',keep.sum(),'of',len(B),'mean',e[keep].mean().round(2),'max',e[keep].max().round(2))
bad=[tuple(A[k].astype(int)) for k in range(len(B)) if not keep[k]]; print('dropped',bad)
errs=[]
idx=np.where(keep)[0]
for k in idx:
    tr=keep.copy(); tr[k]=False
    Hk,_=cv2.findHomography(B[tr].astype(np.float32),R[tr].astype(np.float32))
    rk=cv2.perspectiveTransform(B[None].astype(np.float32),Hk)[0]
    Ck,*_=np.linalg.lstsq(T[tr],(R-rk)[tr],rcond=None); errs.append(np.linalg.norm(rk[k]+T[k]@Ck-R[k]))
print('held-out mean',np.mean(errs).round(2),'95%',np.percentile(errs,95).round(2))
json.dump({'H':Hp.tolist(),'corr':Cr.tolist(),'norm':[960,540,960,540],'img':[1920,1080],'n_holes':int(keep.sum()),
 'note':'external camera (fixed) pixel -> robot world XY at table level; holes mapped through the 5-touch grid of 2026-12-16'},
 open('data/extcam/calib_ext.json','w'),indent=1)
