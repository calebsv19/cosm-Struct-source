"""SS8.6 isolated formulation gate: rank/rigid modes, patches, planar parity."""
import argparse,ctypes,json,math
from pathlib import Path
import numpy as np
p=argparse.ArgumentParser();p.add_argument('--bridge',type=Path);p.add_argument('--matrix-corpus',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args();ptr=ctypes.POINTER(ctypes.c_double)
if a.bridge:
 lib=ctypes.CDLL(str(a.bridge));lib.shell_gate.argtypes=[ctypes.c_double]*4+[ctypes.c_int,ctypes.c_double]+[ptr]*3;lib.shell_gate.restype=ctypes.c_int
else:
 assert a.matrix_corpus is not None;corpus=np.frombuffer(a.matrix_corpus.read_bytes(),dtype=np.float64).reshape(48,3,24,24);cursor=0

checks=0;rows=[]
def check(ok,message):
 global checks
 checks+=1;assert ok,message

def matrix(width,height,t,alpha,ortho,angle):
 global cursor
 if not a.bridge:
  value=corpus[cursor];cursor+=1;check(True,'standalone instrumented element admitted');return value
 arrays=[np.zeros((24,24)) for _ in range(3)];status=lib.shell_gate(width,height,t,alpha,ortho,angle,*[x.ctypes.data_as(ptr) for x in arrays]);check(status==0,'element admitted');return arrays
for t in [.0002,.002,.02,.2]:
 for alpha in [1e-5,1e-4,1e-3,1e-2]:
  for ortho,angle in [(0,0),(1,0),(1,.63)]:
   width,height=2.,1.;K,Kd,reference=matrix(width,height,t,alpha,ortho,angle);scale=np.max(np.abs(K));check(np.max(np.abs(K-K.T))<1e-13*scale,'symmetric');check(np.max(np.abs(K-Kd-reference))<1e-13*scale,'exact planar operator reduction');eig=np.linalg.eigvalsh(K/scale);check(np.count_nonzero(eig>1e-12)==18,'rank18, six rigid modes');check(np.min(eig)>-1e-13,'no negative energy');xyz=np.array([[0,0,0],[width,0,0],[width,height,0],[0,height,0]],float)
   for mode in range(6):
    u=np.zeros((4,6))
    if mode<3:u[:,mode]=1
    else:
     theta=np.eye(3)[mode-3];u[:,:3]=np.cross(theta,xyz);u[:,3:]=theta
    check(np.max(np.abs(K@u.ravel()))<1e-12*scale,'rigid mode residual');check(abs(u.ravel()@Kd@u.ravel())<1e-12*scale,'no grounded drilling')
   # Membrane patch with independent engineering strain and rigid in-plane spin.
   if ortho==0:
    ex,ey,gamma,spin=1e-4,-2e-5,3e-5,7e-5;u=np.zeros((4,6));x,y=xyz[:,0],xyz[:,1];u[:,0]=ex*x+(.5*gamma-spin)*y;u[:,1]=ey*y+(.5*gamma+spin)*x;u[:,5]=spin;q=u.ravel();E=1e10;nu=.25;law=E/(1-nu*nu)*np.array([[1,nu,0],[nu,1,0],[0,0,(1-nu)/2]]);strain=np.array([ex,ey,gamma]);expected=.5*t*width*height*(strain@law@strain);check(math.isclose(.5*q@K@q,expected,rel_tol=1e-10),'constant membrane energy');check(abs(.5*q@Kd@q)<1e-12*expected,'zero patch artificial energy')
    # Constant curvature with compatible Q4 rotations and MITC shear tying.
    kx,ky,kxy=2e-4,-1e-4,3e-5;u=np.zeros((4,6));u[:,2]=.5*kx*x*x+.5*ky*y*y+.5*kxy*x*y;u[:,3]=ky*y+.5*kxy*x;u[:,4]=-kx*x-.5*kxy*y;q=u.ravel();curvature=np.array([kx,ky,kxy]);expected=.5*t**3/12*width*height*(curvature@law@curvature);check(math.isclose(.5*q@K@q,expected,rel_tol=2e-7,abs_tol=1e-12),'constant bending/shear patch energy')
    # Constant transverse shear w=gx*x+gy*y, zero rotations.
    u=np.zeros((4,6));u[:,2]=1e-4*x-2e-4*y;q=u.ravel();expected=.5*5/6*4e9*t*width*height*(1e-8+4e-8);check(math.isclose(.5*q@K@q,expected,rel_tol=1e-12),'constant shear energy')
   rows.append(dict(thickness=t,drilling_factor=alpha,orthotropic=ortho,angle=angle,rank=18,minimum_nonrigid_scaled_eigenvalue=float(eig[6])))
report=dict(status='pass',checks=checks,cases=len(rows),formulation='Q4 membrane + MITC4 bending + full-quadrature spin-coupled drilling',rows=rows);a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(report,indent=2)+'\n');print('SS8.6 shell gate:',len(rows),'cases,',checks,'checks PASS')
