"""Independent global polynomial Ritz Mindlin reference (no MITC/native imports).
Full tensor Gauss integration; Legendre bases with essential boundary factors.
Enriched rotations contain the derivatives of admissible w, preventing a forced
thin-limit shear residual. Orders are qualified by successive-order convergence.
"""
import numpy as np
from numpy.polynomial.legendre import leggauss,legval,legder

def coefficients(mat,t,angle):
 ex=mat['youngs_modulus_pa'];ey=ex;nu=mat['poisson_ratio'];g=ex/(2*(1+nu));gx=gy=g
 if 'orthotropic' in mat:
  o=mat['orthotropic'];ex,ey,nu,g,gx,gy=[o[k] for k in ['ex_pa','ey_pa','nu_xy','gxy_pa','gxz_pa','gyz_pa']]
 q=np.array([[ex,nu*ey,0],[nu*ey,ey,0],[0,0,g*(1-nu*nu*ey/ex)]])/(1-nu*nu*ey/ex)
 c,s=np.cos(angle),np.sin(angle);T=np.array([[c*c,s*s,c*s],[s*s,c*c,-c*s],[-2*c*s,2*c*s,c*c-s*s]])
 bend=(T.T@q@T)*t**3/12;R=np.array([[c,-s],[s,c]]);shear=R@np.diag([gx,gy])@R.T*(5*t/6)
 return bend,shear

def basis1(x,degree,power,length):
 f=(x*(1-x))**power;df=np.zeros_like(x) if power==0 else power*(x*(1-x))**(power-1)*(1-2*x)
 P=[];D=[]
 for i in range(degree+1):
  a=np.zeros(i+1);a[-1]=np.sqrt(2*i+1);p=legval(2*x-1,a);dp=2*legval(2*x-1,legder(a))
  P.append(f*p);D.append((df*p+f*dp)/length)
 return np.asarray(P).T,np.asarray(D).T

def tensor(x,y,dx,dy):return np.einsum('qi,qj->qij',x,y).reshape(len(x),-1),np.einsum('qi,qj->qij',dx,y).reshape(len(x),-1),np.einsum('qi,qj->qij',x,dy).reshape(len(x),-1)

def reference(model,kind,order=8):
 p=model['panels'][0];mat=model['materials'][0];a=model['nodes'][1]['x_m'];b=model['nodes'][3]['y_m'];t=p['thickness_m'];bend,shear=coefficients(mat,t,p.get('material_angle_rad',0))
 def spaces(x,y):
  wp=(2,2) if kind=='clamped' else (1,1) if kind in ['hard_ss','soft_ss'] else (1,0)
  # Hard SS: rx=0 on x boundaries, ry=0 on y boundaries.
  rp=(1,1) if kind=='clamped' else (1,0) if kind=='hard_ss' else (0,0)
  sp=(1,1) if kind=='clamped' else (0,1) if kind=='hard_ss' else (0,0)
  w=tensor(*basis_pair(x,y,order,wp,a,b));rx=tensor(*basis_pair(x,y,order+3,rp,a,b));ry=tensor(*basis_pair(x,y,order+3,sp,a,b))
  nw=w[0].shape[1];nr=rx[0].shape[1];N=nw+2*nr
  B=np.zeros((len(x),3,N));S=np.zeros((len(x),2,N));W=np.zeros((len(x),N))
  W[:,:nw]=w[0];B[:,0,nw+nr:]=-ry[1];B[:,1,nw:nw+nr]=rx[2];B[:,2,nw:nw+nr]=rx[1];B[:,2,nw+nr:]=-ry[2]
  S[:,0,:nw]=w[1];S[:,1,:nw]=w[2];S[:,0,nw+nr:]=ry[0];S[:,1,nw:nw+nr]=-rx[0]
  return W,B,S
 def integrate(bounds):
  z,h=leggauss(order+8);u0,v0,u1,v1=bounds;x=(z+1)*(u1-u0)/2+u0;y=(z+1)*(v1-v0)/2+v0;xx,yy=np.meshgrid(x,y,indexing='ij');weights=np.outer(h,h).ravel()*a*b*(u1-u0)*(v1-v0)/4
  return xx.ravel(),yy.ravel(),weights
 x,y,weights=integrate([0,0,1,1]);W,B,S=spaces(x,y)
 K=np.einsum('qai,ab,qbj,q->ij',B,bend,B,weights,optimize=True)+np.einsum('qai,ab,qbj,q->ij',S,shear,S,weights,optimize=True)
 f=W.T@(weights*mat['density_kg_m3']*t*model['gravity_m_s2'][2])
 for l in model['loads']:
  assert l['kind']=='pressure'
  if 'patch' in l:
   px,py,pw=integrate(l['patch']);f+=spaces(px,py)[0].T@(pw*l['pressure_pa'])
  else:f+=W.T@(weights*l['pressure_pa'])
 scale=np.sqrt(np.diag(K));A=K/scale[:,None]/scale[None,:];u=np.linalg.solve(A,f/scale)/scale
 residual=np.max(np.abs(K@u-f))/max(np.max(np.abs(f)),1e-30)
 def evaluate(points):
  pts=np.asarray(points);w,bb,ss=spaces(pts[:,0]/a,pts[:,1]/b);return w@u,np.einsum('ab,qbi,i->qa',bend,bb,u),np.einsum('ab,qbi,i->qa',shear,ss,u)
 return dict(energy=float(u@f/2),evaluate=evaluate,residual=float(residual),coordinates=len(u))

def basis_pair(x,y,order,powers,a,b):
 vx,dx=basis1(x,order,powers[0],a);vy,dy=basis1(y,order,powers[1],b);return vx,vy,dx,dy
