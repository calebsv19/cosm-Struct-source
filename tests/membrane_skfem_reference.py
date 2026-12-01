"""Independent higher-order continuum reference using scikit-fem Q2 assembly."""
import math
import numpy as np
from skfem import MeshQuad,ElementQuad2,ElementVector,Basis,FacetBasis,BilinearForm,LinearForm,asm,condense,solve
from skfem.helpers import sym_grad

def reference(kind,nx,ny,length=2,height=1,ymin=0,angle=0,orthotropic=None):
 e=10e9;nu=.25;t=.02
 if kind=='bending':nu=0
 ex=ey=e;g=e/(2*(1+nu))
 if orthotropic:ex,ey,g,nu=orthotropic
 denominator=1-nu*nu*ey/ex;co,si=math.cos(angle),math.sin(angle);q=np.array([[co,-si],[si,co]])
 mesh=MeshQuad.init_tensor(np.linspace(0,length,nx+1),np.linspace(ymin,ymin+height,ny+1));element=ElementVector(ElementQuad2());basis=Basis(mesh,element,intorder=4)
 @BilinearForm
 def elasticity(u,v,w):
  a=np.einsum('ai,ab...,bj->ij...',q,sym_grad(u),q);b=np.einsum('ai,ab...,bj->ij...',q,sym_grad(v),q)
  return t*(ex/denominator*a[0,0]*b[0,0]+ey/denominator*a[1,1]*b[1,1]+nu*ey/denominator*(a[0,0]*b[1,1]+a[1,1]*b[0,0])+4*g*a[0,1]*b[0,1])
 k=asm(elasticity,basis);force=np.zeros(basis.N)
 def load(edge,fx,fy):
  nonlocal force
  predicates=[lambda x:np.isclose(x[1],ymin),lambda x:np.isclose(x[0],length),lambda x:np.isclose(x[1],ymin+height),lambda x:np.isclose(x[0],0)]
  fb=FacetBasis(mesh,element,facets=mesh.facets_satisfying(predicates[edge]),intorder=4)
  @LinearForm
  def traction(v,w):return (fx(w.x) if callable(fx) else fx)*v[0]+(fy(w.x) if callable(fy) else fy)*v[1]
  force+=asm(traction,fb)
 if kind=='bending':load(1,lambda x:-12000*x[1]/height**3,0)
 elif kind=='racking':load(2,20000,0)
 elif kind=='tension':load(1,20000,0)
 else:
  sx,sy,tau=(0,0,1e6) if kind=='shear' else (1e6,-.5e6,.3e6)
  for edge,traction in enumerate([(-tau,-sy),(sx,tau),(tau,sy),(-sx,-tau)]):load(edge,t*traction[0],t*traction[1])
 x,y=basis.doflocs;components=basis.split_indices();component=np.zeros(basis.N,dtype=int);component[components[1]]=1
 if kind=='racking':fixed=np.flatnonzero(np.isclose(y,ymin))
 elif kind=='bending':fixed=np.flatnonzero(np.isclose(x,0))
 elif kind=='tension':fixed=np.flatnonzero((np.isclose(x,0)&(component==0))|(np.isclose(x,0)&np.isclose(y,ymin)&(component==1)))
 else:fixed=np.flatnonzero((np.isclose(x,0)&np.isclose(y,ymin))|(np.isclose(x,length)&np.isclose(y,ymin)&(component==1)))
 u=solve(*condense(k,force,D=fixed));energy=.5*float(u@(k@u));residual=k@u-force;reactions=[float(sum(residual[components[0]])),float(sum(residual[components[1]])),float(sum(x[components[1]]*residual[components[1]])-sum(y[components[0]]*residual[components[0]]))]
 grid=np.zeros((2*nx+1,2*ny+1,2))
 for i in range(basis.N):grid[round(x[i]/length*2*nx),round((y[i]-ymin)/height*2*ny),component[i]]=u[i]
 def evaluate(px,py):
  i=min(nx-1,max(0,int(px/length*nx)));j=min(ny-1,max(0,int((py-ymin)/height*ny)));xi=2*(px-i*length/nx)/(length/nx)-1;eta=2*(py-ymin-j*height/ny)/(height/ny)-1
  def lagrange(z):return np.array([z*(z-1)/2,1-z*z,z*(z+1)/2]),np.array([z-.5,-2*z,z+.5])
  ax,dx=lagrange(xi);ay,dy=lagrange(eta);value=np.zeros(2);gradient=np.zeros((2,2))
  for a in range(3):
   for b in range(3):
    node=grid[2*i+a,2*j+b];value+=ax[a]*ay[b]*node;gradient[:,0]+=dx[a]*ay[b]*node*2*nx/length;gradient[:,1]+=ax[a]*dy[b]*node*2*ny/height
  eps=(gradient+gradient.T)/2;local=q.T@eps@q;stress_local=np.array([[ex/denominator*local[0,0]+nu*ey/denominator*local[1,1],2*g*local[0,1]],[2*g*local[0,1],nu*ey/denominator*local[0,0]+ey/denominator*local[1,1]]]);stress=q@stress_local@q.T
  return value,np.array([stress[0,0],stress[1,1],stress[0,1]])
 top=FacetBasis(mesh,element,facets=mesh.facets_satisfying(lambda x:np.isclose(x[1],ymin+height)),intorder=4);topmean=float(np.sum(top.interpolate(u)[0]*top.dx)/length)
 return dict(energy=energy,reactions=reactions,evaluate=evaluate,topmean=topmean,grid=grid,coordinates=basis.N,external_work=float(u@force))
