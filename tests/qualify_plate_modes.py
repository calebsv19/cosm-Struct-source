"""Independent spectra and prescribed-field audits using a test-only C bridge."""
import argparse,ctypes,json,math
from pathlib import Path
import numpy as np

def main():
 p=argparse.ArgumentParser();p.add_argument('--bridge',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();lib=ctypes.CDLL(str(a.bridge));ptr=ctypes.POINTER(ctypes.c_double);lib.plate_test_stiffness.argtypes=[ptr,ctypes.c_double,ctypes.c_double,ctypes.c_int,ptr];lib.plate_test_operators.argtypes=[ptr,ctypes.c_double,ctypes.c_double,ptr,ptr];checks=0;rows=[]
 def address(v):return v.ctypes.data_as(ptr)
 for ratio in [1,2,4]:
  for angle in [0,.37]:
   rot=np.array([[math.cos(angle),-math.sin(angle)],[math.sin(angle),math.cos(angle)]]);xy=np.array([[0,0],[ratio,0],[ratio,1],[0,1]],dtype=float)@rot.T
   for t in [.001,.005,.01,.1]:
    for ortho in [0,1]:
     K=np.zeros((12,12));assert lib.plate_test_stiffness(address(xy),t,.41,ortho,address(K))==0;scale=np.sqrt(np.diag(K));eig=np.linalg.eigvalsh(K/scale[:,None]/scale[None,:]);assert np.max(np.abs(eig[:3]))<1e-9 and eig[3]>1e-10,(ratio,t,angle,ortho,eig);checks+=2;rows.append(dict(aspect=ratio,angle=angle,thickness=t,orthotropic=bool(ortho),null_count=3,smallest_positive_scaled_eigenvalue=float(eig[3])))
   # Physical rigid/pure curvature/twist/shear fields; independent analytic expected strains.
   for mode in ['translation','rx','ry','x_bend','y_bend','twist','x_shear','y_shear']:
    u=np.zeros((4,3));x=xy[:,0];y=xy[:,1];expected=np.zeros(3);shear=np.zeros(2)
    if mode=='translation':u[:,0]=1
    elif mode=='rx':u[:,0]=y;u[:,1]=1
    elif mode=='ry':u[:,0]=-x;u[:,2]=1
    elif mode=='x_bend':u[:,0]=x*x/2;u[:,2]=-x;expected[0]=1
    elif mode=='y_bend':u[:,0]=y*y/2;u[:,1]=y;expected[1]=1
    elif mode=='twist':u[:,0]=x*y;u[:,1]=x;u[:,2]=-y;expected[2]=2
    elif mode=='x_shear':u[:,0]=x;shear[0]=1
    else:u[:,0]=y;shear[1]=1
    for xi,eta in [(-.577,-.577),(.577,-.577),(-.577,.577),(.577,.577),(0,0)]:
     B=np.zeros((3,12));S=np.zeros((2,12));assert lib.plate_test_operators(address(xy),xi,eta,address(B),address(S))==0
     assert np.allclose(B@u.ravel(),expected,rtol=1e-10,atol=1e-10);assert np.allclose(S@u.ravel(),shear,rtol=1e-10,atol=1e-10),(ratio,angle,mode,S@u.ravel());checks+=2
 a.output.write_text(json.dumps(dict(checks=checks,element_cases=rows),indent=2)+'\n')
if __name__=='__main__':main()
