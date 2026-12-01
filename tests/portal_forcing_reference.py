"""Independent scalar sine-forcing references; no native stepping imported."""
import math


def free(w, alpha, time, q0, v0):
    a=alpha/2; wd=math.sqrt(w*w-a*a); C=q0; D=(v0+a*q0)/wd
    q=math.exp(-a*time)*(C*math.cos(wd*time)+D*math.sin(wd*time))
    v=math.exp(-a*time)*((-a*C+wd*D)*math.cos(wd*time)+(-a*D-wd*C)*math.sin(wd*time))
    return q,v


def sine(w, alpha, omega, time, static):
    f=w*w*static; delta=w*w-omega*omega; denominator=delta*delta+(alpha*omega)**2
    if alpha==0 and abs(omega-w)<1e-12*w:
        return static/2*(math.sin(w*time)-w*time*math.cos(w*time)), static*w*w*time/2*math.sin(w*time)
    A=f*delta/denominator; B=-f*alpha*omega/denominator
    qh,vh=free(w,alpha,time,-B,-A*omega)
    return A*math.sin(omega*time)+B*math.cos(omega*time)+qh,A*omega*math.cos(omega*time)-B*omega*math.sin(omega*time)+vh


def analytic(w,alpha,omega,time,static,cutoff):
    if time<=cutoff:return sine(w,alpha,omega,time,static)
    q,v=sine(w,alpha,omega,cutoff,static)
    return free(w,alpha,time-cutoff,q,v)


def newmark(w,alpha,omega,dt,ticks,static,cutoff):
    q=v=a=0.;rows=[(q,v)]
    for k in range(ticks):
        time=(k+1)*dt;f=w*w*static*math.sin(omega*time) if time<=cutoff else 0.
        qp=q+dt*v+dt*dt*a/4;vp=v+dt*a/2
        a=(f-w*w*qp-alpha*vp)/(1+alpha*dt/2+w*w*dt*dt/4)
        q=qp+dt*dt*a/4;v=vp+dt*a/2;rows.append((q,v))
    return rows
