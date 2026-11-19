"""Independent 6-DOF check of the screw robot floating in sewage (no Gazebo): buoyancy by slicing the drum cylinders and sampling the hull box,
gravity, Hydrodynamics-style linear drag on the base link, thrust / yaw / level torques exactly as in screw_drive.py."""
import numpy as np, math, sys

g=9.81; rho=1100.0; Zw=-0.1
r=0.062; Ld=0.356; yd=0.078
masses=dict(base=(3.0,(-0.0199,0,0.034)), dl=(2.4,(0,yd,0)), dr=(2.4,(0,-yd,0)), rot=(0.10,(0.226,0,0.093)), head=(0.15,(0.248,0,0.093)))
M=sum(m for m,_ in masses.values())
com=sum(m*np.array(p) for m,p in masses.values())/M
def box_I(m,x,y,z): return np.diag([m/12*(y*y+z*z),m/12*(x*x+z*z),m/12*(x*x+y*y)])
def cyl_I(m,rr,L): return np.diag([0.5*m*rr*rr, m/12*(3*rr*rr+L*L), m/12*(3*rr*rr+L*L)])
I=np.zeros((3,3))
own={'base':box_I(3.0,0.45,0.28,0.2),'dl':cyl_I(2.4,r,Ld),'dr':cyl_I(2.4,r,Ld),'rot':box_I(.1,.1,.09,.07),'head':box_I(.15,.06,.06,.05)}
for k,(m,p) in masses.items():
    d=np.array(p)-com; I+=own[k]+m*((d@d)*np.eye(3)-np.outer(d,d))
Iinv=np.linalg.inv(I)
BASE_COM=np.array(masses['base'][1])
DRAG=dict(xU=-12.0,yV=-20.0,zW=-35.0,kP=-6.0,mQ=-10.0,nR=-4.0)
HULL=(np.array([-0.195,-0.09,0.054]),np.array([0.025,0.09,0.114]))
hull_pts=np.array([[x,y,z] for x in np.linspace(HULL[0][0],HULL[1][0],9)[:-1]+ (HULL[1][0]-HULL[0][0])/16
                   for y in np.linspace(-.09,.09,9)[:-1]+0.01 for z in np.linspace(.054,.114,7)[:-1]+0.005])
hull_dV=(0.22*0.18*0.06)/len(hull_pts)

def quat_to_R(q):
    w,x,y,z=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def qmul(a,b):
    w1,x1,y1,z1=a; w2,x2,y2,z2=b
    return np.array([w1*w2-x1*x2-y1*y2-z1*z2,w1*x2+x1*w2+y1*z2-z1*y2,w1*y2-x1*z2+y1*w2+z1*x2,w1*z2+x1*y2-y1*x2+z1*w2])

def buoyancy(p,R):
    """force (world) and torque about the composite CoM (world frame)"""
    Fw=np.zeros(3); Tw=np.zeros(3); com_w=p+R@com
    a=R[:,0]                                        # drum axis in world
    up=np.array([0,0,1.0]); n=1-a[2]**2
    for sy in (yd,-yd):
        for xi in (np.arange(30)+0.5)/30*Ld-Ld/2:
            c=p+R@np.array([xi,sy,0.0]); dx=Ld/30
            uv=up-a[2]*a; nu=np.linalg.norm(uv); u=uv/nu
            d=(Zw-c[2])/nu; t=np.clip(d/r,-1,1)
            th=math.acos(-t); A=r*r*(th+t*math.sqrt(1-t*t))
            if A<=1e-12: continue
            cu=-(2/3)*r*(1-t*t)**1.5/(th+t*math.sqrt(1-t*t))
            pt=c+cu*u; F=rho*g*A*dx*up
            Fw+=F; Tw+=np.cross(pt-com_w,F)
    wp=p+(R@hull_pts.T).T
    sub=wp[:,2]<Zw
    if sub.any():
        F=rho*g*hull_dV*up*sub.sum(); cen=wp[sub].mean(0); Fw+=F; Tw+=np.cross(cen-com_w,F)
    return Fw,Tw

def run(T=40.0,dt=0.001,roll0=0,pitch0=0,vcmd=0.0,level=True,align=True,thrust_at="base",z0=-0.14,label=""):
    cr,sr,cp,sp=math.cos(roll0/2),math.sin(roll0/2),math.cos(pitch0/2),math.sin(pitch0/2)
    q=qmul(np.array([cp,0,sp,0]),np.array([cr,sr,0,0])); p=np.array([-12.0,0,z0])-quat_to_R(q)@com*0+np.zeros(3)
    p=np.array([0,0,z0]); v=np.zeros(3); w=np.zeros(3)
    log=[]; vf=0.0; yawf=0.0
    for i in range(int(T/dt)):
        R=quat_to_R(q); t=i*dt
        Fb,Tb=buoyancy(p,R)
        F=Fb+np.array([0,0,-M*g]); Tq=Tb.copy()
        # hydrodynamic drag on base link (force at base CoM, body-frame coefficients, applied like Gazebo's AddWorldWrench)
        vb=R.T@v; wb=R.T@w
        base_com_w=p+R@BASE_COM; com_w=p+R@com
        vbase=vb+np.cross(wb,BASE_COM-com)
        Fd=R@np.array([DRAG['xU']*vbase[0],DRAG['yV']*vbase[1],DRAG['zW']*vbase[2]])
        Td=R@np.array([DRAG['kP']*wb[0],DRAG['mQ']*wb[1],DRAG['nR']*wb[2]])
        F+=Fd; Tq+=Td+np.cross(base_com_w-com_w,Fd)
        # controller (screw_drive.py)
        if t>1.0 and (vcmd!=0 or align or level):
            vx=vb[0]; wz=w[2]
            yaw=math.atan2(R[1,0],R[0,0]); pitch=math.asin(-R[2,0]); roll=math.atan2(R[2,1],R[2,2])
            Fx=12*vcmd+30*(vcmd-vx)
            T=1*0+2*(0-wz)
            if align: T+=-6*((yaw+math.pi)%(2*math.pi)-math.pi)
            tq=np.array([-25*roll if level else 0,-25*pitch if level else 0,T])
            f=Fx*R[:,0]
            at=base_com_w if thrust_at=="base" else p+R@np.array([0,0,0.0])   # drum axis height
            F+=f; Tq+=tq+np.cross(at-com_w,f)
        v+=F/M*dt; w+=(Iinv_w(R)@(Tq-np.cross(w,I_w(R)@w)))*dt
        p+=v*dt
        dq=np.concatenate([[1.0],0.5*w*dt]); q=qmul(dq,q); q/=np.linalg.norm(q)
        if i%100==0:
            R=quat_to_R(q); log.append((t,p[0],p[2],math.degrees(math.atan2(R[2,1],R[2,2])),math.degrees(math.asin(-R[2,0])),math.degrees(math.atan2(R[1,0],R[0,0])),(R.T@v)[0]))
    return np.array(log)
def I_w(R): return R@I@R.T
def Iinv_w(R): return R@Iinv@R.T

def show(lbl,L,every=50):
    print(f"--- {lbl}")
    print("   t[s]   z[m]  roll[deg] pitch[deg] yaw[deg] v[m/s]")
    for row in L[::every]:
        print(f" {row[0]:6.1f} {row[2]:7.3f} {row[3]:8.2f} {row[4]:9.2f} {row[5]:8.2f} {row[6]:7.3f}")
    last=L[-1]; print(f"   FINAL z={last[2]:.3f} roll={last[3]:.2f} pitch={last[4]:.2f} yaw={last[5]:.2f} v={last[6]:.3f}; max|roll|={np.abs(L[:,3]).max():.1f} max|pitch|={np.abs(L[:,4]).max():.1f}")

if __name__=="__main__":
    print("total mass %.2f kg, CoM (%.4f, %.4f, %.4f)"%((M,)+tuple(com)))
    print("inertia diag",np.round(np.diag(I),4))
    show("A passive float, level start (no controller)",run(T=20,vcmd=0,level=False,align=False))
    show("B passive, started with 15 deg roll + 10 deg pitch",run(T=25,roll0=math.radians(15),pitch0=math.radians(10),level=False,align=False),every=30)
    show("C driving 0.12 m/s, controller ON (thrust on base link, leveling + heading hold)",run(T=40,vcmd=0.12),every=40)
    show("D driving 0.12 m/s, NO bindings-only-features: no leveling torque, thrust on base link",run(T=40,vcmd=0.12,level=False,align=False),every=40)
    show("E driving 0.12 m/s, thrust at drum axis (old scheme), no leveling",run(T=40,vcmd=0.12,level=False,align=False,thrust_at="drum"),every=40)
