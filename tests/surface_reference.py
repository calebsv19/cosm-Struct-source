"""Independent Navier series: isotropic hard simply-supported Mindlin rectangle.
Uniform rectangular pressure footprint, no core/FE implementation imports.
"""
import math

def reference(scene,x,y,force,order=61):
 m=scene['model'];p=m['panels'][0];mat=m['materials'][0];a=m['nodes'][1]['x_m']-m['nodes'][0]['x_m'];b=m['nodes'][3]['y_m']-m['nodes'][0]['y_m'];pw,pd=scene['surface']['patch_size_m'];x0=x*(a-pw);y0=y*(b-pd);pressure=-force/(pw*pd);E=mat['youngs_modulus_pa'];nu=mat['poisson_ratio'];t=p['thickness_m'];D=E*t**3/(12*(1-nu*nu));S=5/6*(E/(2*(1+nu)))*t;terms=[];energy=0.
 for i in range(1,order+1):
  kx=math.pi*i/a;ix=(math.cos(kx*x0)-math.cos(kx*(x0+pw)))/kx
  for j in range(1,order+1):
   ky=math.pi*j/b;iy=(math.cos(ky*y0)-math.cos(ky*(y0+pd)))/ky;k2=kx*kx+ky*ky;q=4*pressure*ix*iy/(a*b);w=q/(D*k2*k2)+q/(S*k2);terms.append((kx,ky,w));energy+=.5*pressure*w*ix*iy
 return dict(energy=energy,evaluate=lambda xx,yy:sum(w*math.sin(kx*xx)*math.sin(ky*yy) for kx,ky,w in terms))
