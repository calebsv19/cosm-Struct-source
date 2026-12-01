"""50-digit velocity/trapezoidal oracle for stiff forced plate comparisons.
No native algorithm/factor code is imported. Partial-pivot LU is validation only.
"""
from decimal import Decimal,localcontext
class PlateReference:
 def __init__(self,m,k,c,f,u,v,dt):
  self.context=localcontext();self.context.__enter__().prec=50
  def convert(x):return Decimal(float(x))
  self.n=len(u);self.dt=convert(dt);self.m=[[convert(x) for x in row] for row in m];self.k=[[convert(x) for x in row] for row in k];self.c=[[convert(x) for x in row] for row in c];self.f=list(map(convert,f));self.u=list(map(convert,u));self.v=list(map(convert,v));h=self.dt;n=self.n
  effective=[[self.m[i][j]+h*self.c[i][j]/2+h*h*self.k[i][j]/4 for j in range(n)] for i in range(n)];self.right=[[self.m[i][j]-h*self.c[i][j]/2-h*h*self.k[i][j]/4 for j in range(n)] for i in range(n)];self.effective=self.factor(effective);self.mass=self.factor(self.m)
 def factor(self,a):
  a=[row[:] for row in a];n=self.n;piv=list(range(n))
  for j in range(n):
   p=max(range(j,n),key=lambda i:abs(a[i][j]));a[j],a[p]=a[p],a[j];piv[j],piv[p]=piv[p],piv[j]
   for i in range(j+1,n):
    a[i][j]/=a[j][j]
    for k in range(j+1,n):a[i][k]-=a[i][j]*a[j][k]
  return a,piv
 def solve(self,factor,b):
  a,piv=factor;n=self.n;x=[b[i] for i in piv]
  for i in range(n):x[i]-=sum((a[i][j]*x[j] for j in range(i)),Decimal(0))
  for i in reversed(range(n)):x[i]=(x[i]-sum((a[i][j]*x[j] for j in range(i+1,n)),Decimal(0)))/a[i][i]
  return x
 def advance(self,old,new):
  h=self.dt;old=Decimal(float(old));new=Decimal(float(new));n=self.n
  rhs=[sum((self.right[i][j]*self.v[j]-h*self.k[i][j]*self.u[j] for j in range(n)),Decimal(0))+h*(old+new)*self.f[i]/2 for i in range(n)];v=self.solve(self.effective,rhs);self.u=[self.u[i]+h*(self.v[i]+v[i])/2 for i in range(n)];self.v=v
  rhs=[new*self.f[i]-sum((self.c[i][j]*v[j]+self.k[i][j]*self.u[j] for j in range(n)),Decimal(0)) for i in range(n)];a=self.solve(self.mass,rhs)
  return list(map(float,self.u+self.v)),list(map(float,a))
 def close(self):self.context.__exit__(None,None,None)
