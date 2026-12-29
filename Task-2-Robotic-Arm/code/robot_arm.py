"""4-DOF robotic arm: geometry (CadQuery), kinematics and pick-and-place simulation.
Run from this folder: pip install cadquery matplotlib pillow vtk numpy ; python robot_arm.py
Units: mm, degrees.
"""
import os, csv
from math import *
import numpy as np, cadquery as cq, vtk, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image, ImageDraw

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
D1, L2, L3, L4, CUBE = 150, 200, 160, 80, 40
LIMITS = [(-170,170), (-15,165), (-150,0), (-150,60)]
PICK, PLACE, TRAVEL = np.array([250,0,20.]), np.array([0,250,20.]), 160

def ik(p):
    x,y,z = p
    t1 = atan2(y,x); r = hypot(x,y); dz = z+L4-D1
    c3 = (r*r+dz*dz-L2*L2-L3*L3)/(2*L2*L3)
    assert -1 <= c3 <= 1, 'out of reach'
    t3 = -acos(c3)
    t2 = atan2(dz,r)-atan2(L3*sin(t3), L2+L3*cos(t3))
    q = np.degrees([t1, t2, t3, -pi/2-t2-t3])
    for v,(a,b) in zip(q,LIMITS):
        assert a <= v <= b, ('joint limit', q)
    return q

def fk(q):
    t1,t2,t3,t4 = np.radians(q)
    u = np.array([cos(t1), sin(t1), 0]); k = np.array([0,0,1.])
    d = lambda a: cos(a)*u + sin(a)*k
    s = D1*k; e = s+L2*d(t2); w = e+L3*d(t2+t3); tip = w+L4*d(t2+t3+t4)
    return [np.zeros(3), s, e, w, tip]

V = lambda p: cq.Vector(*map(float,p))
def cyl(r, a, b):
    a,b = np.array(a,float), np.array(b,float); h = np.linalg.norm(b-a)
    return cq.Workplane().add(cq.Solid.makeCylinder(r, h, V(a), V((b-a)/h)))
def box(center, xdir, zdir, sx, sy, sz):
    return cq.Workplane(cq.Plane(origin=V(center), xDir=V(xdir), normal=V(zdir))).box(sx,sy,sz)

def parts(q, opening, cube_pos):
    O,s,e,w,tip = fk(q); t1 = radians(q[0])
    u = np.array([cos(t1),sin(t1),0]); n = np.array([-sin(t1),cos(t1),0]); k = np.array([0,0,1.])
    def link(a,b,width,height):
        x = (b-a)/np.linalg.norm(b-a)
        return box((a+b)/2, x, np.cross(x,n), np.linalg.norm(b-a), width, height)
    P = [('base',cyl(60,(0,0,0),(0,0,40)),(.25,.27,.3)),
         ('turret',cyl(40,(0,0,40),(0,0,D1-28)).union(box(s-12*k,u,k,50,70,40)),(.35,.38,.42)),
         ('shoulder_joint',cyl(28,s-42*n,s+42*n),(.15,.15,.17)),
         ('upper_arm',link(s,e,40,36),(.95,.55,.1)),
         ('elbow_joint',cyl(24,e-34*n,e+34*n),(.15,.15,.17)),
         ('forearm',link(e,w,32,28),(.95,.55,.1)),
         ('wrist_joint',cyl(19,w-28*n,w+28*n),(.15,.15,.17))]
    down = -k; along = lambda d: w+d*down
    P.append(('gripper_palm',cyl(10,w,along(28)).union(box(along(34),u,k,30,86,12)),(.3,.33,.38)))
    for i,sg in enumerate((1,-1)):
        c = along(67.5)+sg*(opening/2+4)*n
        P.append((f'finger_{i+1}',box(c,u,k,18,8,55),(.6,.62,.66)))
    P += [('object_cube',box(cube_pos,(1,0,0),k,CUBE,CUBE,CUBE),(.1,.4,.85)),
          ('pick_pad',box((PICK[0],PICK[1],-2),(1,0,0),k,70,70,4),(.2,.65,.3)),
          ('place_pad',box((PLACE[0],PLACE[1],-2),(1,0,0),k,70,70,4),(.8,.2,.2)),
          ('table',box((100,100,-9),(1,0,0),k,480,480,10),(.82,.78,.7))]
    return P

s5 = lambda x: 10*x**3-15*x**4+6*x**5
def build():
    above = lambda p: np.array([p[0],p[1],TRAVEL])
    home = np.array([0,90,-90,-90.])
    frames=[]; cube=PICK.copy(); held=False; opening=60.; t=0.; q=home
    def emit(name,qq,dt):
        nonlocal q,cube,t
        q=qq; t+=dt
        if held: cube=fk(q)[4].copy()
        frames.append((round(t,3),name,q.copy(),opening,cube.copy(),held))
    def joint(name,target,T,n=30):
        q0=q.copy()
        for i in range(1,n+1): emit(name,q0+(target-q0)*s5(i/n),T/n)
    def line(name,a,b,T,n=20):
        for i in range(1,n+1): emit(name,ik(a+(b-a)*s5(i/n)),T/n)
    def grip(name,target,T=.6,n=8):
        nonlocal opening
        o0=opening
        for i in range(1,n+1): opening=o0+(target-o0)*i/n; emit(name,q,T/n)
    emit('1 Home',home,0)
    joint('2 Move above pick',ik(above(PICK)),2)
    line('3 Lower to object',above(PICK),PICK,1.5)
    grip('4 Close gripper',CUBE); held=True
    line('5 Lift object',PICK,above(PICK),1.5)
    joint('6 Rotate to place side',ik(above(PLACE)),2.5,36)
    line('7 Lower object',above(PLACE),PLACE,1.5)
    held=False; grip('8 Open gripper',60)
    line('9 Retract',PLACE,above(PLACE),1.2)
    joint('10 Return home',home,2.5,36)
    return frames

def actor(wp,color):
    v,tri=wp.val().tessellate(.3,.2)
    pts=vtk.vtkPoints()
    for p in v: pts.InsertNextPoint(p.x,p.y,p.z)
    cells=vtk.vtkCellArray()
    for face in tri:
        cells.InsertNextCell(3)
        for i in face: cells.InsertCellPoint(i)
    pd=vtk.vtkPolyData(); pd.SetPoints(pts); pd.SetPolys(cells)
    nm=vtk.vtkPolyDataNormals(); nm.SetInputData(pd); nm.SetFeatureAngle(35)
    mapper=vtk.vtkPolyDataMapper(); mapper.SetInputConnection(nm.GetOutputPort())
    a=vtk.vtkActor(); a.SetMapper(mapper); a.GetProperty().SetColor(*color)
    a.GetProperty().SetAmbient(.35); a.GetProperty().SetDiffuse(.75)
    return a

ren=vtk.vtkRenderer(); ren.SetBackground(1,1,1)
win=vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(1000,750)
def render(frame,view=(720,-560,520),up=(0,0,1)):
    t,name,q,op,cube,held=frame
    ren.RemoveAllViewProps()
    for _,wp,c in parts(q,op,cube): ren.AddActor(actor(wp,c))
    cam=ren.GetActiveCamera(); cam.SetFocalPoint(80,80,130); cam.SetPosition(*view); cam.SetViewUp(*up)
    cam.ParallelProjectionOn(); cam.SetParallelScale(300); ren.ResetCameraClippingRange(); win.Render()
    f=vtk.vtkWindowToImageFilter(); f.SetInput(win); f.Update(); im=f.GetOutput()
    w,h,_=im.GetDimensions()
    from vtk.util.numpy_support import vtk_to_numpy
    img=Image.fromarray(vtk_to_numpy(im.GetPointData().GetScalars()).reshape(h,w,-1)[::-1].copy())
    d=ImageDraw.Draw(img)
    d.text((16,12),f'{name}   t = {t:4.1f} s',fill=(0,0,0),font_size=24)
    d.text((16,44),'J1 %.1f   J2 %.1f   J3 %.1f   J4 %.1f deg'%tuple(q),fill=(0,0,0),font_size=20)
    return img

if __name__=='__main__':
    frames=build()
    for p in (PICK,PLACE): assert np.allclose(fk(ik(p))[4],p,atol=1e-6)
    for f in frames:
        pts=fk(f[2])
        assert min(p[2] for p in pts[1:]) >= PICK[2]-1e-6
        for v,(a,b) in zip(f[2],LIMITS): assert a-1e-6<=v<=b+1e-6
    assert np.allclose(frames[-1][4],PLACE,atol=1e-6)
    last={}
    for f in frames: last[f[1]]=f
    os.makedirs(os.path.join(OUT,'screenshots'),exist_ok=True)
    os.makedirs(os.path.join(OUT,'cad'),exist_ok=True)
    for key,f in last.items():
        n,label=key.split(' ',1)
        render(f).save(f'{OUT}/screenshots/{int(n):02d}_{label.replace(" ","_")}.png')
    render(last['5 Lift object'],(80,80,1200),(0,1,0)).save(f'{OUT}/screenshots/view_top.png')
    render(last['3 Lower to object'],(80,-1000,130)).save(f'{OUT}/screenshots/view_front.png')
    imgs=[render(f).resize((700,525)) for f in frames]
    dur=[max(60,int(1000*(frames[i][0]-frames[i-1][0]))) if i else 500 for i in range(len(frames))]
    imgs[0].save(f'{OUT}/pick_and_place.gif',save_all=True,append_images=imgs[1:],duration=dur,loop=0)
    with open(f'{OUT}/joint_trajectory.csv','w',newline='') as fh:
        c=csv.writer(fh); c.writerow('time_s phase J1 J2 J3 J4 gripper_mm tcp_x tcp_y tcp_z'.split())
        for t,n,q,op,cube,h in frames: c.writerow([t,n,*q.round(2),round(op,1),*fk(q)[4].round(1)])
    fig,ax=plt.subplots(figsize=(8,4.2))
    for i,l in enumerate(['J1 base','J2 shoulder','J3 elbow','J4 wrist']):
        ax.plot([f[0] for f in frames],[f[2][i] for f in frames],label=l)
    ax.set_xlabel('Time (s)'); ax.set_ylabel('Joint angle (deg)'); ax.grid(alpha=.3); ax.legend(ncol=4,fontsize=8)
    fig.tight_layout(); fig.savefig(f'{OUT}/screenshots/joint_angles.png',dpi=180)
    asm=cq.Assembly(name='robot_arm')
    for nm,wp,c in parts(ik(PICK),CUBE,PICK): asm.add(wp,name=nm,color=cq.Color(*c))
    asm.export(f'{OUT}/cad/robot_arm_assembly.step')
    for nm,p in (('pick',PICK),('place',PLACE),('above_pick',[250,0,TRAVEL]),('above_place',[0,250,TRAVEL])):
        print(nm,ik(p).round(2))
    print(len(frames),'frames,',frames[-1][0],'s')
