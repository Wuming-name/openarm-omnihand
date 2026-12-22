"""Offline scene seed only. Run in repo root next to wrist_review.py."""
import argparse, tempfile, hashlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as Rot
from unittest.mock import patch
import mujoco as mj
from calibration.core import T, inv, load, save, transform, Board, gap
from calibration.arm import Arm, ref
import wrist_review as wr
from teach_openarm import candidates

def pose(d,wh):
    obs=Board(dict(board_mm=wh),d["camera"]["rgb"])
    n=obs.estimate(d["ids"],d["uv"])["N"]
    # ChArUco x,y along panel x,y. Printed face z=0, back positive.
    R=np.array([[0.,0.,-1],[-1.,0.,0.],[0.,1.,0.]])
    panel=T(R,[.070,0,.11375])
    Y=panel@T(np.eye(3),[-wh[0]/2000,-wh[1]/2000,0])
    return np.array(d["B_T_G"])@Y@inv(n),Y,panel,obs

def build(c,X,panel,intr,guards=False,split_base=False,height_mm=698.):
    import xml.etree.ElementTree as et
    file=Path(__file__).with_name("A_panel.stl").resolve()
    if hashlib.sha256(file.read_bytes()).hexdigest()!="49d11596a36d0333c7f855c7392d349f9e31d0e40e471d1071c2feb7b694d22d":raise ValueError("A_panel.stl mismatch")
    # Visual mesh is never used as a convex collider, particularly at the clamp.
    def nums(v):return ' '.join(map(str,v))
    def frame(t):return dict(pos=nums(t[:3,3]),quat=nums(np.roll(Rot.from_matrix(t[:3,:3]).as_quat(),1)))
    with tempfile.TemporaryDirectory() as tmp:
        def change(root):
            wr.rebuild(root,tmp)
            if split_base:
                from .audit import segment_base
                segment_base(root,tmp,height_mm)
            wb=root.find("worldbody")
            arm=root.find(".//body[@name='openarm_right_link7']")
            from .load_model import restore_wrist
            restore_wrist(arm,c)
            world=ArmWorld@X
            if guards:
                from .audit import add_guards
                add_guards(root, arm, panel, world, ArmWorld, frame, nums,height_mm)
            visual=dict(contype="0",conaffinity="0",group="1")
            et.SubElement(root.find("asset"),"mesh",name="plateA",file=str(file),scale=".001 .001 .001")
            et.SubElement(arm,"geom",name="printed_panel",type="mesh",mesh="plateA",rgba=".94 .94 .93 1",**frame(panel),**visual)
            wh=np.array(size)/1000
            for i in range(7):
                for j in range(5):
                    if (i+j)%2: continue
                    mid=panel@T(np.eye(3),[((i+.5)/7-.5)*wh[0],((j+.5)/5-.5)*wh[1],-.00025])
                    et.SubElement(arm,"geom",type="box",size=nums([wh[0]/14,wh[1]/10,.0002]),rgba=".15 .18 .23 1",**frame(mid),**visual)
            flip=np.diag([1.,-1.,-1.,1.])
            et.SubElement(wb,"camera",name="RGB_seed",fovy=str(np.degrees(2*np.arctan(intr["height"]/(2*intr["K"][1][1])))),**frame(world@flip))
            et.SubElement(wb,"geom",type="box",size=".045 .0125 .0125",rgba=".05 .5 .86 1",**frame(world@T(np.eye(3),[0,0,-.0125])),**visual)
            et.SubElement(wb,"geom",type="box",size=".65 .65 .005",pos=nums([0,0,ArmWorld[2,3]-1.005]),rgba=".3 .4 .5 .25",**visual)
            k=np.array(intr["K"])
            rays=[world[:3,3]+world[:3,:3]@np.linalg.solve(k,[u,v,1])*.53 for u,v in [(0,0),(intr["width"],0),(intr["width"],intr["height"]),(0,intr["height"])]]
            for i,b in enumerate(rays):
                for a in (world[:3,3],rays[i-1]):
                    et.SubElement(wb,"geom",type="capsule",size=".001",fromto=nums(np.r_[a,b]),rgba=".2 .75 1 .55",**visual)
        with patch.object(wr.model,'apply_wrist_decomposition',change):
            return Arm(c)

def visible(q):
    N=inv(X)@sim.fk(q)@Y
    if min(transform(N,board.outer)[:,2])<.1:return -1
    p=board.project(N,board.outer)
    return float(np.min(np.c_[p,np.array([intr['width'],intr['height']])-p]))

def explore(q,margin):
    rng=np.random.default_rng(19649)
    pool=[]
    for _ in range(600):
        d=np.deg2rad(rng.uniform(-1,1,7)*[7,6,9,10,17,18,21])
        x=q+d
        if np.any(x<sim.lo+.025) or np.any(x>sim.hi-.025) or visible(x)<margin:continue
        n=inv(X)@sim.fk(x)@Y
        center=transform(n,np.r_[board.wh/2,0.])
        normal=n[:3,2]
        if center@normal < .43*np.linalg.norm(center):continue
        feat=np.r_[center/.07,normal/.3,n[:3,0]/.45]
        pool.append((x,feat))
    n=inv(X)@sim.fk(q)@Y
    feats=[np.r_[transform(n,np.r_[board.wh/2,0.])/.07,n[:3,2]/.3,n[:3,0]/.45]]
    chosen=[]
    while pool and len(chosen)<30:
        dist=np.linalg.norm(np.asarray([v for x,v in pool])[:,None,:]-np.asarray(feats)[None,:,:],axis=-1).min(1)
        i=int(dist.argmax())
        if dist[i]<.35:break
        x,feat=pool.pop(i)
        clearance=min(visible(q+(x-q)*u) for u in np.linspace(0,1,25))
        if clearance<margin:continue
        try:duration=sim.path(q,x)
        except ValueError:continue
        j=int(np.argmax(abs(x-q)))
        chosen.append(dict(q=x,seconds=duration,joint=j+1,delta_deg=round(np.degrees(x[j]-q[j])),
                           border_px=clearance,all_delta_deg=np.rad2deg(x-q)))
        feats.append(feat)
    return chosen

def run():
    global X,Y,board,intr,ArmWorld,size,sim
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--second',default='runs/teach_20261222_193649')
    p.add_argument('--first',default='runs/teach_20261222_192114')
    p.add_argument('--mm',nargs=2,type=float)
    p.add_argument('--viewer',action='store_true')
    p.add_argument('--margin',type=float,default=20)
    a=p.parse_args()
    folder=Path(a.second)
    d=load(folder/'reference.json')
    c=d['config']
    if hashlib.sha256(Path(c['model']).read_bytes()).hexdigest()!=d['model_sha256']:raise ValueError('model mismatch')
    intr=d['camera']['rgb']
    size=a.mm or c['board_mm']
    q=np.array(d['q'])
    X,Y,panel,board=pose(d,size)
    base=Arm(c)
    ArmWorld=base.world
    if not np.allclose(base.fk(q),d["B_T_G"],atol=1e-5):raise ValueError('FK mismatch')
    print('SECOND seed B_T_C (m):\n',X,'\nXYZ mm',X[:3,3]*1000,'board mm',size)
    report=dict(offline_only=True,board_mm=size,B_T_C_seed=X,G_T_A_seed=Y,W_T_C_seed=ArmWorld@X,model_sha256=d['model_sha256'])
    first=Path(a.first)/'reference.json'
    if first.exists():
        one=load(first)
        if one['camera']['serial']!=d['camera']['serial'] or one['model_sha256']!=d['model_sha256']:raise ValueError('records mismatch')
        x1=pose(one,size)[0]
        report.update(first_seed=x1,disagreement_mm_deg=gap(x1,X))
        print('FIRST seed XYZ mm',x1[:3,3]*1000,'difference mm, deg',gap(x1,X))
    sim=build(c,X,panel,intr)
    assert np.allclose(sim.fk(q),base.fk(q))
    print('Board edge clearance at reference px',visible(q))
    good=[]
    for t in candidates(sim,q):
        goal=np.array(t["q"])
        clearance=min(visible(q+(goal-q)*u) for u in np.linspace(0,1,25))
        print('J%d %+d deg   min border %.1f px'%(t['joint'],t['delta_deg'],clearance))
        if clearance>=a.margin:good.append(t)
    report["original_in_frame"]=good
    good=explore(q,a.margin)
    print("Multi-axis pose search. Viewer labels show only the largest joint change.")
    report['preview_only']=good
    dest=folder/('scene_seed_%gx%g.json'%tuple(size))
    save(dest,report)
    print('OFFLINE ONLY: no environment, wiring, board collisions, mass or occlusion validation.')
    print('In-frame candidates',len(good),'report',dest,flush=True)
    if a.viewer:
        sim.fk(q)
        wr.preview(sim,q,good)

if __name__=='__main__':run()
