import sys,math,subprocess
pitch=math.radians(float(sys.argv[1])); roll=math.radians(float(sys.argv[2])) if len(sys.argv)>2 else 0
# quaternion from roll(x) then pitch(y)
cr,sr=math.cos(roll/2),math.sin(roll/2); cp,sp=math.cos(pitch/2),math.sin(pitch/2)
w=cr*cp; x=sr*cp; y=cr*sp; z=-sr*sp
req='name:"cavus_screw" position:{x:-12 y:-1.2 z:-0.14} orientation:{x:%f y:%f z:%f w:%f}'%(x,y,z,w)
r=subprocess.run(['gz','service','-s','/world/cavus_sewer/set_pose','--reqtype','gz.msgs.Pose','--reptype','gz.msgs.Boolean','--timeout','3000','--req',req],capture_output=True,text=True)
print(r.stdout.strip() or r.stderr.strip())
