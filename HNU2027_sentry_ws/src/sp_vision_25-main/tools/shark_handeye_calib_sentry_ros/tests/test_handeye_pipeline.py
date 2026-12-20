"""Render a known fixed checkerboard and run the real offline solver on saved q data."""
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import cv2
import numpy as np
import yaml

solver, camera_config, session_config = sys.argv[1:]
cfg=yaml.safe_load(Path(camera_config).read_text())
K=np.array(cfg["camera_matrix"],dtype=float).reshape(3,3)
D=np.array(cfg["distort_coeffs"],dtype=float)
X_R=np.array([[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]])
X_t=np.array([100.,-20.,40.])
B_R=X_R.copy()
B_t=np.array([2200.,165.,120.])

def rotation(yaw,pitch,roll):
    cy,sy=math.cos(yaw),math.sin(yaw)
    cp,sp=math.cos(pitch),math.sin(pitch)
    cr,sr=math.cos(roll),math.sin(roll)
    return np.array([[cy,-sy,0],[sy,cy,0],[0,0,1.]]) @ np.array(
        [[cp,0,sp],[0,1,0],[-sp,0,cp]]) @ np.array([[1.,0,0],[0,cr,-sr],[0,sr,cr]])

def quat(yaw,pitch,roll):
    cy,sy=math.cos(yaw/2),math.sin(yaw/2)
    cp,sp=math.cos(pitch/2),math.sin(pitch/2)
    cr,sr=math.cos(roll/2),math.sin(roll/2)
    return [cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy,
            cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy]

with tempfile.TemporaryDirectory(prefix="handeye_pipeline_") as tmp:
    folder=Path(tmp)
    shutil.copyfile(camera_config,folder/"camera_config.yaml")
    session=yaml.safe_load(Path(session_config).read_text())
    # This is a verified synthetic convention, not a claim about vehicle hardware.
    session["attitude"]["verified"]=True
    session["frames"]["R_gimbal2imubody_verified"]=True
    session["intrinsics"]["verified_for_active_camera"]=True
    (folder/"session_config.yaml").write_text(yaml.safe_dump(session))
    (folder/"dataset.json").write_text(json.dumps({"schema_version":3,"protocol":"ros2_auto_aim"}))
    poses=[(y,p,0.015*math.sin(i)) for i,(y,p) in enumerate(
        ( (y,p) for y in np.linspace(-0.14,0.14,6) for p in np.linspace(-0.11,0.11,4) ))]
    scale=2
    for i,(yaw,pitch,roll) in enumerate(poses,1):
        G=rotation(yaw,pitch,roll)
        R=X_R.T @ G.T @ B_R
        t=X_R.T @ (G.T @ B_t-X_t)
        rvec=cv2.Rodrigues(R)[0]
        img=np.full((1240*scale,1624*scale),235,dtype=np.uint8)
        for row in range(9):
            for col in range(12):
                if (row+col)%2: continue
                square=np.array([[(col-1)*30,(row-1)*30,0],
                                 [col*30,(row-1)*30,0],
                                 [col*30,row*30,0],
                                 [(col-1)*30,row*30,0]],dtype=float)
                points=cv2.projectPoints(square,rvec,t,K,D)[0].reshape(-1,2)*scale
                cv2.fillConvexPoly(img,np.rint(points).astype(np.int32),10,cv2.LINE_AA)
        img=cv2.resize(img,(1624,1240),interpolation=cv2.INTER_AREA)
        cv2.imwrite(str(folder/f"{i}.jpg"),img,[cv2.IMWRITE_JPEG_QUALITY,98])
        q=quat(yaw,pitch,roll)
        (folder/f"{i}.txt").write_text(" ".join(f"{x:.15g}" for x in q))
        # Euler values deliberately zero; reconstruction would fail multi-axis excitation.
        (folder/f"{i}.pose.json").write_text(json.dumps({
            "schema_version":3,"protocol":"ros2_auto_aim","attitude_source":"quaternion_wxyz",
            "sample_time_ms":None,"ros_header_stamp_ns":1700000000000000000+i*20000000,
            "pose_steady_timestamp_ns":10000000000+i*20000000,
            "q_wxyz":q,"raw_q_wxyz":q,"yaw_rad":0,"pitch_rad":0,"roll_rad":0}))
    def run(*extra):
        return subprocess.run([solver,"--input="+str(folder),"--output="+str(folder/"result.yaml"),
                               "--bootstrap=0",*extra],text=True,stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT,timeout=70)
    result=run()
    assert result.returncode==0,result.stdout
    out=yaml.safe_load((folder/"result.yaml").read_text())
    recovered_R=np.array(out["R_camera2gimbal"]).reshape(3,3)
    recovered_t=np.array(out["t_camera2gimbal"])*1000
    angle=np.linalg.norm(cv2.Rodrigues(X_R.T @ recovered_R)[0])*180/math.pi
    distance=np.linalg.norm(recovered_t-X_t)
    assert angle<0.6 and distance<15,(angle,distance,result.stdout)
    assert out["validation"]=="passed" and out["samples_used"]>=20,out
    assert out["pose_source"]=="json=24 txt=0",out
    print(f"PASS: 24 synthetic images + received q -> solver, rotation error={angle:.3f}deg, translation error={distance:.2f}mm")
    # Unverified input must fail; diagnostic override must never be labelled passed.
    session["attitude"]["verified"]=False
    (folder/"session_config.yaml").write_text(yaml.safe_dump(session))
    result=run()
    assert result.returncode!=0 and "unverified" in result.stdout,result.stdout
    result=run("--allow-unverified=true","--allow-overwrite=true")
    assert result.returncode==0,result.stdout
    out=yaml.safe_load((folder/"result.yaml").read_text())
    assert out["diagnostic_only"] and out["validation"]=="diagnostic_only_unverified",out
    # Mismatched JSON/TXT should fail rather than silently picking one.
    wrong=json.loads((folder/"1.pose.json").read_text()); wrong["q_wxyz"]=[1,0,0,0]
    (folder/"1.pose.json").write_text(json.dumps(wrong))
    result=run("--allow-unverified=true")
    assert result.returncode!=0 and "mismatch" in result.stdout,result.stdout
    print("PASS: unverified gate, diagnostic labelling and JSON/TXT consistency")
