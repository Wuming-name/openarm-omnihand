"""OpenArm calibration/eye-to-hand: read-only teaching + offline joint preview.
Run from repository root. Requires the Ubuntu read_only_probe Reader patch.
No motor commands, servo, executable plan or writes to site/hardware settings.
"""
import argparse
from collections import deque
import hashlib
import time
from pathlib import Path
import cv2 as cv
import numpy as np
from calibration.arm import Arm, ref
from calibration.core import load, save
from calibration.camera import Camera

def reduce_window(rows, board):
    if len(rows)<15 or rows[-1][2]["host"]-rows[0][2]["host"]<0.6:
        raise ValueError("Waiting for 0.6 s + 15 frames")
    stamps=[r[2] for r in rows]
    dt=np.diff([s["host"] for s in stamps])
    if dt.min()<=0 or dt.max()>.20 or np.any(np.diff([s["rgb_frame"] for s in stamps])<=0):
        raise ValueError("Frame gap")
    if max(abs(s["host"]-s["feedback_host"]) for s in stamps)>.05:
        raise ValueError("Host time mismatch")
    q=np.stack([s["q"] for s in stamps])
    if np.ptp(q,axis=0).max()>.003:
        raise ValueError("Joint drift")
    if np.max(abs(np.median([s["v"] for s in stamps],axis=0)))>=.018:
        raise ValueError("Median velocity high")
    ids=sorted(set.intersection(*(set(r[3]["ids"]) for r in rows)))
    if len(ids)<18:
        raise ValueError("Few common corners")
    pixels=np.array([[dict(zip(o["ids"],o["uv"]))[i] for i in ids] for _,_,_,o in rows])
    if pixels.std(0).max()>1:
        raise ValueError("Board moving")
    uv=np.median(pixels,0)
    o=board.estimate(ids,uv)
    index=int(np.argmin(((pixels-uv)**2).mean((1,2))))
    return index,dict(**o,q=np.median(q,0),history=stamps,corners=pixels,
                      peak_abs_v=np.abs([s["v"] for s in stamps]).max(0))

def candidates(arm,q):
    q=np.array(q,float)
    arm.fk(q)
    for hit in arm.d.contact:
        if hit.dist<.006:
            print("起点模型接触距离 mm",round(hit.dist*1000,3),*[arm.m.geom(i).name for i in hit.geom])
    result=[]
    for j,deg in [(5,10),(6,11),(4,12),(3,7)]:
        for sign in (1,-1):
            target=q.copy()
            target[j]+=np.deg2rad(sign*deg)
            try:
                duration=arm.path(q,target)
            except ValueError as e:
                print("跳过",j+1,sign*deg,e)
                continue
            result.append(dict(joint=j+1,delta_deg=sign*deg,q=target,seconds=duration))
    return result

def viewer(arm):
    import mujoco.viewer
    v=mujoco.viewer.launch_passive(arm.m,arm.d)
    with v.lock():
        import mujoco as mj
        # Leave world/base intact. A visual floor only, no collision geometry.
        h=float(arm.d.xanchor[0,2])-1.0
        mj.mjv_initGeom(v.user_scn.geoms[0],mj.mjtGeom.mjGEOM_BOX,
            np.array([.65,.65,.005]),np.array([0.,0.,h-.005]),np.eye(3).ravel(),
            np.array([.35,.4,.45,.32],dtype=np.float32))
        v.user_scn.ngeom=1
        v.cam.distance=1.65
        v.cam.azimuth=135
        v.cam.elevation=-18
        v.cam.lookat[:]=(arm.pose(0)[:3,3]+arm.pose(7)[:3,3])/2
    return v

def digest(c):
    return hashlib.sha256(Path(c["model"]).read_bytes()).hexdigest()

def simulate(path):
    data=load(path/"reference.json")
    c=data["config"]
    if digest(c)!=data["model_sha256"]:
        raise ValueError("模型文件已变更")
    arm=Arm(c)
    q=np.array(data["q"])
    arm.fk(q)
    print("地面仅为约 1 m 高度参考，不参与碰撞检查。")
    print("示教起点，未模拟从下垂到起点的动作。无真实环境及可见性保证。")
    with viewer(arm) as v:
        for pose in data["preview_only"]:
            target=np.array(pose["q"])
            print("预演 J%d %+d°，再返回示教点"%(pose["joint"],pose["delta_deg"]))
            for a,b in [(q,target),(target,q)]:
                t0=time.monotonic()
                while v.is_running():
                    elapsed=time.monotonic()-t0
                    with v.lock():
                        arm.fk(ref(a,b,elapsed,pose["seconds"])[0])
                    v.sync()
                    if elapsed>=pose["seconds"]: break
                    time.sleep(.02)
                if not v.is_running(): return
        while v.is_running():
            v.sync()
            time.sleep(.05)

def record(args):
    from calibration.drive import Reader
    c=load("runs/site.json")
    c.update(board_mm=args.board_mm,dimensions_verified=False,live_reviewed=False,
             serial="944122072253")
    hw=load("runs/hardware.json")
    if hw["arm_channel"]!="can1": raise ValueError("只允许已核对的 can1")
    arm=Arm(c)
    reader=Reader("runs/hardware.json",read_only_probe=True)
    cam=v=None
    try:
        def state():
            x=reader.state()
            if any(s["status"]!=0 for s in reader.bus.states.values()):
                raise RuntimeError("非未使能状态，退出示教")
            return x
        arm.fk(state()[0])
        cam=Camera(c)
        if args.viewer: v=viewer(arm)
        rows=deque(maxlen=32)
        deadline=None
        name="OpenArm | Teach only"
        cv.namedWindow(name,cv.WINDOW_NORMAL)
        cv.resizeWindow(name,1120,630)
        while True:
            im,z,s=cam.read()
            q,dq,tau,when=state()
            s.update(q=q,v=dq,tau=tau,feedback_host=when)
            if v:
                if not v.is_running(): break
                with v.lock(): arm.fk(q)
                v.sync()
            show=im.copy()
            ready=None
            try:
                o=cam.board.detect(im)
            except ValueError:
                rows.clear()
                label="Show board"
            else:
                for pt in o["uv"]: cv.circle(show,tuple(np.int32(pt)),4,(0,230,50),-1)
                N=o["N"]
                cv.drawFrameAxes(show,cam.board.K,cam.board.D,cv.Rodrigues(N[:3,:3])[0],N[:3,3].copy(),.045)
                label=f"{len(o['ids'])}/24 RMS {o['rms']:.2f}px "
                rows.append((im,z,s,o))
                try:
                    ready=reduce_window(rows,cam.board)
                    label+="READY"
                except ValueError as e:
                    label+=str(e) if str(e).isascii() else "Check RMS"
            if deadline is not None:
                label+=f" | {max(0,deadline-time.monotonic()):.1f}s"
            for i,line in enumerate([label,"S save | T 10s timer | C cancel | Q exit",
                    "deg: "+" ".join("%.1f"%a for a in np.rad2deg(q))]):
                cv.putText(show,line,(10,32+30*i),cv.FONT_HERSHEY_SIMPLEX,.7,(0,200,255),2)
            cv.imshow(name,show)
            k=cv.waitKey(1)&255
            if k in (27,113) or cv.getWindowProperty(name,cv.WND_PROP_VISIBLE)<1:break
            if k==116: deadline=time.monotonic()+10
            if k==99: deadline=None
            if k==115 or (deadline is not None and time.monotonic()>=deadline):
                deadline=None
                if ready is None:
                    print("未保存，重新按 T 或 S",label,flush=True)
                    continue
                idx,data=ready
                color,depth,frame,_=rows[idx]
                M=arm.fk(data["q"])
                data.update(config=c,camera=cam.meta,options=cam.options(),frame=frame,
                    B_T_G=M,C_T_A=data["N"],model_sha256=digest(c),channel="can1",
                    j1_height_approx_m=1.0,preview_only=candidates(arm,data["q"]))
                out=Path("runs")/time.strftime("teach_%Y%m%d_%H%M%S")
                out.mkdir(exist_ok=False)
                for file,pic in [("color.png",color),("depth_raw.png",depth)]:
                    if not cv.imwrite(str(out/file),pic):raise IOError(file)
                save(out/"reference.json",data)
                print("已保存",out,"候选数",len(data["preview_only"]),flush=True)
                if not data["preview_only"]: print("无合格候选，仅显示示教起点，检查模型与现场。")
                print("python teach_openarm.py --preview",out,flush=True)
                break
    finally:
        reader.close()
        if cam:cam.pipe.stop()
        if v:v.close()
        cv.destroyAllWindows()

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--preview",type=Path)
    p.add_argument("--viewer",action="store_true")
    p.add_argument("--board-mm",nargs=2,type=float,default=[210.,150.])
    args=p.parse_args()
    if args.preview:simulate(args.preview)
    else:record(args)
