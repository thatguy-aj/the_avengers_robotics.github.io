#!/usr/bin/env python3
"""Render a Betaflight SITL trajectory CSV as a 3D telemetry replay.
Python standard library + ffmpeg. Does not connect to or control any aircraft.
"""
import argparse, bisect, csv, math, shutil, subprocess
from pathlib import Path

W,H=1280,720
FPS=20
BG=(12,21,32); PANEL=(19,32,46); WHITE=(237,245,250); MUTED=(153,177,194)
GRID=(43,66,79); TEAL=(60,223,192); BLUE=(90,159,255); GOLD=(255,189,82)
FONT={}
for line in '''A 0E 11 11 1F 11 11 11
B 1E 11 11 1E 11 11 1E
C 0F 10 10 10 10 10 0F
D 1E 11 11 11 11 11 1E
E 1F 10 10 1E 10 10 1F
F 1F 10 10 1E 10 10 10
G 0F 10 10 13 11 11 0F
H 11 11 11 1F 11 11 11
I 1F 04 04 04 04 04 1F
J 07 02 02 02 12 12 0C
K 11 12 14 18 14 12 11
L 10 10 10 10 10 10 1F
M 11 1B 15 15 11 11 11
N 11 19 15 13 11 11 11
O 0E 11 11 11 11 11 0E
P 1E 11 11 1E 10 10 10
Q 0E 11 11 11 15 12 0D
R 1E 11 11 1E 14 12 11
S 0F 10 10 0E 01 01 1E
T 1F 04 04 04 04 04 04
U 11 11 11 11 11 11 0E
V 11 11 11 11 11 0A 04
W 11 11 11 15 15 1B 11
X 11 11 0A 04 0A 11 11
Y 11 11 0A 04 04 04 04
Z 1F 01 02 04 08 10 1F
0 0E 11 13 15 19 11 0E
1 04 0C 04 04 04 04 0E
2 0E 11 01 02 04 08 1F
3 1E 01 01 0E 01 01 1E
4 02 06 0A 12 1F 02 02
5 1F 10 10 1E 01 01 1E
6 0E 10 10 1E 11 11 0E
7 1F 01 02 04 08 08 08
8 0E 11 11 0E 11 11 0E
9 0E 11 11 0F 01 01 0E
. 00 00 00 00 00 0C 0C
: 00 0C 0C 00 0C 0C 00
- 00 00 00 1F 00 00 00
/ 01 01 02 04 08 10 10
+ 00 04 04 1F 04 04 00
( 02 04 08 08 08 04 02
) 08 04 02 02 02 04 08'''.splitlines():
    k,*v=line.split(); FONT[k]=[int(x,16) for x in v]

def rect(b,x,y,w,h,c):
    x,y,w,h=map(int,(x,y,w,h)); x0=max(0,x); x1=min(W,x+w); y0=max(0,y); y1=min(H,y+h)
    if x1<=x0 or y1<=y0:return
    span=bytes(c)*(x1-x0)
    for yy in range(y0,y1):
        p=(yy*W+x0)*3;b[p:p+len(span)]=span

def dot(b,x,y,r,c):
    x,y,r=round(x),round(y),round(r)
    for yy in range(-r,r+1):
        dx=math.isqrt(max(0,r*r-yy*yy));rect(b,x-dx,y+yy,2*dx+1,1,c)

def line(b,a,z,c,r=1):
    x,y=a; u,v=z; steps=max(1,math.ceil(max(abs(u-x),abs(v-y))))
    for i in range(steps+1):
        t=i/steps;xx=round(x+(u-x)*t);yy=round(y+(v-y)*t)
        rect(b,xx-r,yy-r,2*r+1,2*r+1,c)

def dashed(b,a,z,c):
    d=math.dist(a,z); n=max(1,math.ceil(d/12))
    for i in range(0,n,2):
        p=i/n;q=min(1,(i+1)/n)
        line(b,tuple(a[j]+(z[j]-a[j])*p for j in range(2)),tuple(a[j]+(z[j]-a[j])*q for j in range(2)),c,0)

def text(b,x,y,s,c=WHITE,scale=2):
    for ch in str(s).upper():
        for j,row in enumerate(FONT.get(ch,[0]*7)):
            for i in range(5):
                if row & (1<<(4-i)):rect(b,x+i*scale,y+j*scale,scale,scale,c)
        x+=6*scale

def ellipse(b,x,y,rx,ry,c,r=1):
    for i in range(64):
        a=2*math.pi*i/64; q=2*math.pi*(i+1)/64
        line(b,(x+rx*math.cos(a),y+ry*math.sin(a)),(x+rx*math.cos(q),y+ry*math.sin(q)),c,r)

COLS=['time_s','east_m','north_m','altitude_m','ve_mps','vn_mps','vu_mps','heading_deg']
def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('csv',type=Path);ap.add_argument('mp4',type=Path);args=ap.parse_args()
    with args.csv.open(newline='') as f: rows=[tuple(float(r[k]) for k in COLS) for r in csv.DictReader(f)]
    if len(rows)<2 or any(not all(map(math.isfinite,r)) for r in rows):raise SystemExit('Invalid trajectory')
    times=[r[0] for r in rows]
    if any(b<=a for a,b in zip(times,times[1:])):raise SystemExit('Trajectory time must increase')
    duration=times[-1]-times[0]
    if not shutil.which('ffmpeg'):raise SystemExit('ffmpeg is required')
    emin=min(-5,min(r[1] for r in rows)-3);emax=max(35,max(r[1] for r in rows)+3)
    nmin=min(-5,min(r[2] for r in rows)-3);nmax=max(50,max(r[2] for r in rows)+3)
    zmin=min(0,min(r[3] for r in rows));zmax=max(10,max(r[3] for r in rows))
    def raw(e,n,z=0):return (e-.48*n,-.24*e-.49*n-1.1*z)
    corners=[raw(e,n,z) for e in (emin,emax) for n in (nmin,nmax) for z in (zmin,zmax)]
    xmin=min(p[0] for p in corners);xmax=max(p[0] for p in corners);ymin=min(p[1] for p in corners);ymax=max(p[1] for p in corners)
    sc=min(700/(xmax-xmin),440/(ymax-ymin))
    def project(e,n,z=0):
        x,y=raw(e,n,z);return (410+(x-(xmin+xmax)/2)*sc,384+(y-(ymin+ymax)/2)*sc)
    base=bytearray(bytes(BG)*(W*H))
    rect(base,24,108,790,535,PANEL);rect(base,834,108,422,535,PANEL)
    text(base,30,23,'SEARCH AND RESCUE',WHITE,4);text(base,32,62,'BETAFLLIGHT SITL / AUTONOMOUS WAYPOINT MISSION'.replace('BETAFLLIGHT','BETAFLIGHT'),MUTED,2)
    text(base,858,130,'LIVE TELEMETRY REPLAY',TEAL,2)
    text(base,45,126,'3D FLIGHT PATH / ENU METRES',MUTED,2)
    for e in range(math.ceil(emin/5)*5,math.floor(emax/5)*5+1,5):line(base,project(e,nmin),project(e,nmax),GRID,0)
    for n in range(math.ceil(nmin/5)*5,math.floor(nmax/5)*5+1,5):line(base,project(emin,n),project(emax,n),GRID,0)
    # Configured mission_land targets, in the harness's ENU coordinate system.
    home=(0,0,0);wp1=(0,40,10);wp2=(25,40,10);land=(25,40,0)
    for a,b in [(home,wp1),(wp1,wp2),(wp2,land)]:dashed(base,project(*a),project(*b),(106,123,140))
    for p,label,c,offset in [(home,'HOME',BLUE,(-55,12)),(wp1,'WP 1',GOLD,(-60,-24)),(wp2,'WP 2',GOLD,(12,-24)),(land,'LAND',BLUE,(13,10))]:
        q=project(*p);dot(base,*q,6,c);text(base,int(q[0])+offset[0],int(q[1])+offset[1],label,c,2)
        if p[2]:dashed(base,q,project(p[0],p[1]),GRID)
    rect(base,47,607,24,4,TEAL);text(base,80,600,'ACTUAL TRAJECTORY',MUTED,2)
    dashed(base,(335,609),(365,609),(106,123,140));text(base,375,600,'PLANNED ROUTE',MUTED,2)
    text(base,30,665,'RECORDED SIMULATION DATA / NOT A HARDWARE FLIGHT',MUTED,2)
    text(base,30,692,'CLOSED-LOOP BETAFLIGHT MOTION MODEL / DRONE ICON NOT TO SCALE',MUTED,1)
    trail=bytearray(base);previous=None;idx=0
    args.mp4.parent.mkdir(parents=True,exist_ok=True)
    cmd=['ffmpeg','-hide_banner','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r',str(FPS),'-i','-','-an','-c:v','libx264','-preset','ultrafast','-crf','19','-pix_fmt','yuv420p','-movflags','+faststart',str(args.mp4)]
    proc=subprocess.Popen(cmd,stdin=subprocess.PIPE)
    total=math.ceil((duration+2)*FPS)+1
    try:
        for i in range(total):
            t=min(times[-1],times[0]+i/FPS)
            while idx+1<len(rows) and times[idx+1]<=t:idx+=1
            a=rows[idx];b=rows[min(idx+1,len(rows)-1)];f=(t-a[0])/(b[0]-a[0]) if b[0]>a[0] else 0
            e,n,z,ve,vn,vu=[a[j]+(b[j]-a[j])*f for j in range(1,7)]
            heading=(a[7]+((b[7]-a[7]+180)%360-180)*f)%360
            p=project(e,n,z)
            if previous is not None:line(trail,previous,p,TEAL,1)
            previous=p;frame=bytearray(trail)
            ground=project(e,n);dashed(frame,p,ground,(79,111,129));ellipse(frame,*ground,14,6,(76,103,119),0)
            angle=math.radians(heading);rotors=[]
            for front,side in [(1,1),(1,-1),(-1,1),(-1,-1)]:
                de=1.65*(front*math.sin(angle)+side*math.cos(angle));dn=1.65*(front*math.cos(angle)-side*math.sin(angle))
                rotors.append(project(e+de,n+dn,z))
            for q in rotors:line(frame,p,q,WHITE,2)
            for q in rotors:ellipse(frame,*q,12,6,TEAL,1);dot(frame,*q,3,WHITE)
            dot(frame,*p,8,BG);dot(frame,*p,5,WHITE)
            nose=project(e+2*math.sin(angle),n+2*math.cos(angle),z);line(frame,p,nose,GOLD,1)
            metrics=[('ELAPSED TIME',f'{t-times[0]:05.1f} S'),('ALTITUDE',f'{z:.1f} M'),('GROUND SPEED',f'{math.hypot(ve,vn):.1f} M/S'),('POSITION E / N',f'{e:.1f} / {n:.1f} M'),('HEADING',f'{heading:.0f} DEG')]
            for j,(label,value) in enumerate(metrics):
                y=171+j*81;text(frame,858,y,label,MUTED,2);text(frame,858,y+23,value,WHITE,3);rect(frame,858,y+61,372,1,GRID)
            end=t>=times[-1];text(frame,858,588,'RECORDED END' if end else 'REPLAY IN PROGRESS',TEAL,2)
            rect(frame,858,615,372,6,GRID);rect(frame,858,615,372*(t-times[0])/duration,6,TEAL)
            proc.stdin.write(frame)
            if i%200==0:print(f'Rendering {i/FPS:.0f} / {duration+2:.0f} seconds',flush=True)
    finally:
        proc.stdin.close();rc=proc.wait()
    if rc:raise SystemExit(f'ffmpeg failed: {rc}')
    print(f'Video saved: {args.mp4} ({len(rows)} recorded samples, {duration:.2f} s flight data)',flush=True)
if __name__=='__main__':main()
