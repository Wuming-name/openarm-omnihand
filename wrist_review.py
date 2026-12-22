"""Offline only. Compare original and segmented collision envelopes for a teaching record."""
import argparse, tempfile, hashlib
from pathlib import Path
from unittest.mock import patch
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial import ConvexHull
from calibration.core import load
from calibration.arm import Arm
import rl_ppo.model as model

orig=model.apply_wrist_decomposition
def split(polys,axis,d):
    sides=[[],[]]
    for p in polys:
        delta=p[:,axis]-d
        if delta.max()<=0: sides[0].append(p);continue
        if delta.min()>=0: sides[1].append(p);continue
        parts=[[],[]]
        for i,v in enumerate(p):
            if delta[i]*delta[i-1]<0:
                w=v+(p[i-1]-v)*(delta[i]/(delta[i]-delta[i-1]))
                for u in parts:u.append(w)
            for k in (0,1):
                if delta[i]*(2*k-1)>=0:parts[k].append(v)
        for k in (0,1):
            if len(parts[k])>=3:sides[k].append(np.array(parts[k]))
    return sides

def rebuild(root,tmp):
    result=orig(root)
    old=root.find(".//geom[@name='collision_openarm_right_link5_0_piece0']")
    parent=root.find(".//body[@name='openarm_right_link5']")
    asset=root.find('asset')
    path=Path(asset.find("mesh[@name='%s']"%old.get("mesh")).get("file"))
    lines=path.read_text().splitlines()
    v=np.array([l.split()[1:] for l in lines if l.startswith('v ')],float)
    f=np.array([l.split()[1:] for l in lines if l.startswith('f ')],int)-1
    if v.shape[1]!=3 or f.shape!=(7210,3):raise ValueError("Unexpected wrist mesh")
    # Partition at the fork, then across its two tines. No surface deletion.
    low,high=split(v[f],2,.519)
    parts=[low]
    for side in split(high,0,0):
        parts.extend(split(side,2,.538))
    for i,part in enumerate(parts):
        points=np.unique(np.vstack(part),axis=0)
        hull=ConvexHull(points)
        name="offline_fork_%d"%i
        file=Path(tmp)/(name+".obj")
        faces=hull.simplices.copy()
        a,b,c=points[faces].transpose(1,0,2)
        flip=(np.cross(b-a,c-a)*hull.equations[:,:3]).sum(1)<0
        faces[flip]=faces[flip,::-1]
        idx=np.unique(faces)
        file.write_text("".join("v %.12g %.12g %.12g\n"%tuple(p) for p in points[idx])+
                        "".join("f %d %d %d\n"%tuple(t) for t in np.searchsorted(idx,faces)+1))
        ET.SubElement(asset,"mesh",name=name,file=str(file.resolve()))
        ET.SubElement(parent,"geom",dict(old.attrib,name=name,mesh=name))
    parent.remove(old)
    return result

def preview(arm, q, plans):
    # Keep GL setup, rendering and shutdown on one thread.
    import glfw
    import mujoco as mj
    import time
    from calibration.arm import ref
    print("Preview: MuJoCo", mj.__version__, "GLFW", glfw.get_version_string(), flush=True)
    if not glfw.init():
        raise RuntimeError("GLFW init failed. Check DISPLAY.")
    window = ctx = None
    try:
        window = glfw.create_window(1120, 720, "OpenArm | offline preview", None, None)
        if not window:
            raise RuntimeError("Cannot create GLFW window")
        glfw.make_context_current(window)
        glfw.swap_interval(1)
        arm.fk(q)
        camera, opt = mj.MjvCamera(), mj.MjvOption()
        camera.distance, camera.azimuth, camera.elevation = 1.65, 135, -18
        camera.lookat[:] = (arm.pose(0)[:3,3] + arm.pose(7)[:3,3]) / 2
        floor = np.array([0., 0., arm.d.xanchor[0,2] - 1.005])
        scene = mj.MjvScene(arm.m, maxgeom=2000)
        ctx = mj.MjrContext(arm.m, mj.mjtFontScale.mjFONTSCALE_150)
        prev = glfw.get_cursor_pos(window)
        def scroll(win, dx, dy):
            camera.distance = float(np.clip(camera.distance * np.exp(-.1*dy), .1, 8))
        glfw.set_scroll_callback(window, scroll)
        def render(title):
            nonlocal prev
            glfw.poll_events()
            if (glfw.window_should_close(window) or glfw.get_key(window, glfw.KEY_ESCAPE)
                    or glfw.get_key(window, glfw.KEY_Q)):
                return False
            x,y = glfw.get_cursor_pos(window)
            if glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT):
                camera.azimuth -= (x - prev[0]) * .35
                camera.elevation = float(np.clip(camera.elevation - (y - prev[1]) * .35, -89, 89))
            prev = x,y
            w,h = glfw.get_framebuffer_size(window)
            if w and h:
                mj.mjv_updateScene(arm.m,arm.d,opt,None,camera,mj.mjtCatBit.mjCAT_ALL,scene)
                if scene.ngeom < scene.maxgeom:
                    mj.mjv_initGeom(scene.geoms[scene.ngeom],mj.mjtGeom.mjGEOM_BOX,
                        np.array([.65,.65,.005]),floor,np.eye(3).ravel(),
                        np.array([.35,.4,.45,.32],dtype=np.float32))
                    scene.ngeom += 1
                rect = mj.MjrRect(0,0,w,h)
                mj.mjr_render(rect,scene,ctx)
                mj.mjr_overlay(mj.mjtFont.mjFONT_NORMAL,mj.mjtGridPos.mjGRID_TOPLEFT,
                               rect,title,"",ctx)
                glfw.swap_buffers(window)
            time.sleep(.01)
            return True

        for i,pose in enumerate(plans,1):
            goal = np.asarray(pose["q"])
            tag = "%d/%d  J%d %+d deg" % (i,len(plans),pose["joint"],pose["delta_deg"])
            print("Preview",tag,flush=True)
            for start,end,phase in ((q,goal,"out"),(goal,q,"return")):
                begin = time.monotonic()
                while True:
                    elapsed = time.monotonic()-begin
                    arm.fk(ref(start,end,elapsed,pose["seconds"])[0])
                    if not render(tag+"  "+phase+"  |  Q exit"):
                        print("Stopped before completion",flush=True)
                        return
                    if elapsed >= pose["seconds"]:
                        break
            print("Returned",tag,flush=True)
        print("Playback complete. Q / Esc to close.",flush=True)
        while render("Playback complete  |  Q / Esc to close"):
            glfw.wait_events_timeout(.05)
    finally:
        print("Closing renderer",flush=True)
        try:
            if ctx is not None:
                ctx.free()
        finally:
            if window:
                glfw.destroy_window(window)
            glfw.terminate()
        print("Renderer closed",flush=True)

def compare(config,poses,show=False):
    baseline=Arm(config)
    with tempfile.TemporaryDirectory() as tmp:
        with patch.object(model,"apply_wrist_decomposition",lambda r:rebuild(r,tmp)):
            test=Arm(config)
    for label,q in poses:
        q=np.array(q,float)
        print(label,"deg",np.round(np.rad2deg(q),3))
        if not np.allclose(baseline.fk(q),test.fk(q),rtol=0,atol=1e-9):raise ValueError("FK differs")
        for name,a in [('original',baseline),('offline',test)]:
            a.fk(q)
            contacts=[(round(h.dist*1000,4),*[a.m.geom(i).name for i in h.geom]) for h in a.d.contact]
            print(name, 'deepest contact mm',min(contacts,default=None))
            try:a.check(q)
            except ValueError as e:print('start rejected',e)
            else:print('start accepted by model')
        from teach_openarm import candidates
        plans=candidates(test,q)
        print('offline candidates',len(plans),'/ 8',flush=True)
        if show and plans:
            preview(test,q,plans)
    return test

if __name__=='__main__':
    import faulthandler
    faulthandler.enable()
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path,nargs='+')
    p.add_argument('--viewer',action='store_true')
    args=p.parse_args()
    previous=None
    for folder in args.folder:
        d=load(folder/'reference.json')
        if hashlib.sha256(Path(d["config"]["model"]).read_bytes()).hexdigest()!=d["model_sha256"]:raise ValueError("Model mismatch")
        print("RMS px",d["rms"],"IDs",len(d["ids"]),"board mm",d["config"]["board_mm"])
        if previous is not None:
            from scipy.spatial.transform import Rotation
            def delta(key):
                r1=np.array(previous[key])[:3,:3]
                r2=np.array(d[key])[:3,:3]
                return np.degrees(Rotation.from_matrix(r1.T@r2).magnitude())
            print("Relative rotation deg: arm %.3f, board %.3f, difference %.3f"%(delta("B_T_G"),delta("C_T_A"),abs(delta("B_T_G")-delta("C_T_A"))))
        previous=d
        compare(d['config'],[(str(folder),d['q'])],args.viewer)
