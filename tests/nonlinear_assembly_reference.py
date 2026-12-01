"""Validation only: complex-step scalar energy and fourth-order Gauss ODE.

Reference K/M/nullspace/equilibrium are independent quadrature/SVD/AD. All modes
are retained. No native matrices, Newton steps or Newmark trajectory are used.
The complex-step gradient is checked against the separate second-order Jet.
"""
import math
import numpy as np
from loaded_assembly_reference import solve,evaluate

def pulse(t):
    if t>=.24:return 0.
    x=t/.12 if t<.12 else (t-.12)/.12
    value=x**3*(10-15*x+6*x*x)
    return value if t<.12 else 1-value

class Reference:
    def __init__(self,scene,masses,excitation):
        self.scene=scene;self.base=solve(scene,masses);self.phi=self.base['phi'];self.lam=self.base['eigen'];self.eq=self.base['u'];self.force=self.phi.T@np.asarray(excitation)
        nodes={v['id']:(i,v['x_m'],v['y_m']) for i,v in enumerate(scene['nodes'])};materials={v['id']:v for v in scene['materials']};sections={v['id']:v for v in scene['sections']}
        ix=[];rx=[];ry=[];ax=[];bend=[]
        for member in scene['members']:
            a,xa,ya=nodes[member['node_a']];b,xb,yb=nodes[member['node_b']];L=math.hypot(xb-xa,yb-ya);s=sections[member['section']];E=materials[member['material']]['youngs_modulus_pa'];A=s['width_m']*s['height_m']
            ix.append([3*a+j for j in range(3)]+[3*b+j for j in range(3)]);rx.append(xb-xa);ry.append(yb-ya);ax.append(E*A/(2*L));bend.append(2*E*A*s['height_m']**2/(12*L))
        self.ix=np.array(ix);self.rx=np.array(rx);self.ry=np.array(ry);self.L=np.hypot(rx,ry);self.ax=np.array(ax);self.bend=np.array(bend)
        springs=[]
        for c in scene['connections']:
            if c['kind']=='elastic':
                for j in range(3):
                    if c['dof_mask']&(1<<j):springs.append((3*nodes[c['node_a']][0]+j,3*nodes[c['node_b']][0]+j,c['stiffness'][j]))
        self.springs=springs;self.imag=1e-25*self.phi.T.astype(complex)*1j;self.held=self.phi.T@self.base['g']

    def energy(self,u):
        q=u[...,self.ix];dx=q[...,3]-q[...,0];dy=q[...,4]-q[...,1]
        x,y=self.rx+dx,self.ry+dy;l=np.sqrt(x*x+y*y)
        ext=(2*(self.rx*dx+self.ry*dy)+dx*dx+dy*dy)/(l+self.L)
        phi=np.arctan((self.rx*y-self.ry*x)/(self.rx*x+self.ry*y));a=q[...,2]-phi;b=q[...,5]-phi
        value=np.sum(self.ax*ext*ext+self.bend*(a*a+a*b+b*b),axis=-1)
        for ia,ib,k in self.springs:value+=.5*k*(u[...,ib]-u[...,ia])**2
        return value

    def gradient(self,q):
        return self.energy(self.eq+self.phi@q+self.imag).imag/1e-25

    def integrate(self,dt,end=.5):
        n=len(self.lam);y=np.zeros((n,2));a=np.array([[.25,.25-math.sqrt(3)/6],[.25+math.sqrt(3)/6,.25]]);c=np.array([.5-math.sqrt(3)/6,.5+math.sqrt(3)/6])
        A=np.zeros((n,2,2));A[:,0,1]=1;A[:,1,0]=-self.lam;A[:,1,1]=-1
        B=np.zeros((n,4,4))
        for i in range(2):
            for j in range(2):B[:,2*i:2*i+2,2*j:2*j+2]=(np.eye(2) if i==j else 0)-dt*a[i,j]*A
        inv=np.linalg.inv(B);history=[self.eq.copy()];maximum_iterations=0
        for tick in range(round(end/dt)):
            stages=np.tile(y,(1,2));time=tick*dt
            def forcing(stages):
                f=np.zeros((n,2,2))
                for i in range(2):
                    q=stages[:,2*i];f[:,i,1]=pulse(time+c[i]*dt)*self.force-(self.gradient(q)-self.held-self.lam*q)
                return f
            for iteration in range(25):
                f=forcing(stages);rhs=np.tile(y[:,None,:],(1,2,1))+dt*np.einsum('ij,njk->nik',a,f)
                new=np.einsum('nij,nj->ni',inv,rhs.reshape(n,4))
                delta=new-stages;change=np.max(abs(delta));stages=new
                # Modal displacement [sqrt(kg)*m] and velocity [sqrt(kg)*m/s]
                # have different scales; a mixed-unit maximum falsely refused
                # converged stiff-mode velocities at roundoff (~7e-13).
                if np.max(abs(delta[:,::2]))<2e-13 and np.max(abs(delta[:,1::2]))<2e-11:break
            else:raise AssertionError(f'Independent Gauss stage convergence: tick={tick} dt={dt} displacement_change={np.max(abs(delta[:,::2]))} change={change}')
            maximum_iterations=max(maximum_iterations,iteration+1);f=forcing(stages)
            y+=dt*.5*np.sum(np.einsum('nij,nsj->nsi',A,stages.reshape(n,2,2))+f,axis=1)
            history.append(self.eq+self.phi@y[:,0])
        return np.array(history),maximum_iterations
