import re,math,sys
t=open(sys.argv[1]).read()
msgs=t.split('header {')[1:]
step=int(sys.argv[2]) if len(sys.argv)>2 else 1
rows=[]
for m in msgs:
    try:
        s=re.search(r'sec: (\d+)(?:\s+nsec: (\d+))?',m); p=re.search(r'position \{\s*x: (\S+)\s*y: (\S+)\s*z: (\S+)',m).groups()
        q=re.search(r'orientation \{\s*x: (\S+)\s*y: (\S+)\s*z: (\S+)\s*w: (\S+)',m).groups()
    except Exception: continue
    if s is None: continue
    x,y,z,w=map(float,q)
    roll=math.degrees(math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)));pitch=math.degrees(math.asin(max(-1,min(1,2*(w*y-z*x)))))
    yaw=math.degrees(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))
    rows.append((int(s.group(1))+int(s.group(2) or 0)*1e-9,float(p[0]),float(p[1]),float(p[2]),roll,pitch,yaw))
print(len(rows),'msgs')
last=-1e9
for r in rows:
    if r[0]-last>=float(sys.argv[3]) if len(sys.argv)>3 else 3:
        print('t=%6.1f x=%.3f y=%.3f z=%.4f roll=%.2f pitch=%.2f yaw=%.2f'%r); last=r[0]
