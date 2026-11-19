import sys,re,math,subprocess,os
def get(topic='/screw/odom'):
    t=subprocess.run(['gz','topic','-e','-t',topic,'-n','1'],capture_output=True,text=True,timeout=30).stdout
    s=re.search(r'sec: (\d+)(?:\s+nsec: (\d+))?',t); 
    p=re.search(r'position \{\s*x: (\S+)\s*y: (\S+)\s*z: (\S+)',t).groups()
    q=re.search(r'orientation \{\s*x: (\S+)\s*y: (\S+)\s*z: (\S+)\s*w: (\S+)',t).groups()
    x,y,z,w=map(float,q)
    roll=math.degrees(math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)));pitch=math.degrees(math.asin(max(-1,min(1,2*(w*y-z*x)))))
    yaw=math.degrees(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))
    return float(s.group(1))+int(s.group(2) or 0)*1e-9,[float(v) for v in p],roll,pitch,yaw
if __name__=='__main__':
    n=int(sys.argv[1]) if len(sys.argv)>1 else 5; dt=float(sys.argv[2]) if len(sys.argv)>2 else 3
    import time
    for i in range(n):
        t,p,r,pi,ya=get(); print('t=%6.1f x=%.3f y=%.3f z=%.4f roll=%.2f pitch=%.2f yaw=%.2f'%(t,p[0],p[1],p[2],r,pi,ya),flush=True); time.sleep(dt)
