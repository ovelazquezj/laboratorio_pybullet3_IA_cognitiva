# -*- coding: utf-8 -*-
"""
Laboratorio PyBullet Showcase (Local GUI + DIRECT)

Versión local del laboratorio:
- No instala dependencias dentro del script.
- Por defecto abre PyBullet en modo GUI (ventana interactiva).
- Mantiene utilidades de cámara para modo DIRECT (grabación), pero en GUI se recomienda observar en la ventana.
- Guarda artefactos (GIF/APNG) en ./artifacts si usas --record.

Uso:
  python laboratorio_pybullet_showcase_local.py
  python laboratorio_pybullet_showcase_local.py --mode DIRECT --record
"""

from __future__ import annotations

import os
import time
import math
import argparse
from typing import Callable, List, Optional

import numpy as np
import pybullet as p
import pybullet_data

# Opcionales (solo se usan si --record o si quieres tablas bonitas)
try:
    import imageio.v2 as imageio  # type: ignore
except Exception:
    imageio = None  # type: ignore

try:
    from numpngw import write_apng  # type: ignore
except Exception:
    write_apng = None  # type: ignore

try:
    import pandas as pd  # type: ignore
except Exception:
    pd = None  # type: ignore


def connect(mode: str = "GUI") -> int:
    """Conecta a PyBullet. En local, GUI es lo recomendado para visualizar."""
    mode_u = mode.upper()
    if mode_u == "GUI":
        cid = p.connect(p.GUI)
        p.resetDebugVisualizerCamera(
            cameraDistance=2.0,
            cameraYaw=45,
            cameraPitch=-25,
            cameraTargetPosition=[0, 0, 0.3],
        )
        p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)
        p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 1)
    else:
        cid = p.connect(p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    return cid


def reset_world(gravity=(0, 0, -9.81), dt=1 / 240):
    p.resetSimulation()
    p.setGravity(*gravity)
    p.setTimeStep(dt)
    p.setRealTimeSimulation(0)


def setup_camera(distance=2.0, yaw=45, pitch=-25, target=(0, 0, 0.3),
                 fov=60, w=640, h=360, near=0.01, far=10):
    view = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=list(target),
        distance=distance,
        yaw=yaw,
        pitch=pitch,
        roll=0,
        upAxisIndex=2
    )
    proj = p.computeProjectionMatrixFOV(fov=fov, aspect=w / h, nearVal=near, farVal=far)
    return view, proj, w, h


def render_rgb(view, proj, w, h, prefer_hardware=False):
    """Renderiza un frame RGB en modo DIRECT."""
    renderer = p.ER_TINY_RENDERER
    if prefer_hardware:
        renderer = p.ER_BULLET_HARDWARE_OPENGL
    img = p.getCameraImage(width=w, height=h, viewMatrix=view, projectionMatrix=proj, renderer=renderer)
    rgba = np.array(img[2], dtype=np.uint8).reshape(h, w, 4)
    return rgba[:, :, :3]


def simulate(steps: int,
             step_hook: Optional[Callable[[int], None]] = None,
             realtime: bool = False,
             dt: float = 1 / 240):
    """Simula 'steps'. Si realtime=True, duerme dt para ver movimiento en GUI."""
    for i in range(steps):
        if step_hook is not None:
            step_hook(i)
        p.stepSimulation()
        if realtime:
            time.sleep(dt)


def simulate_and_record(steps, view, proj, w, h,
                        step_hook: Optional[Callable[[int], None]] = None,
                        every=2,
                        prefer_hardware=False):
    """Simula y retorna frames para guardar (DIRECT)."""
    frames: List[np.ndarray] = []
    for i in range(steps):
        if step_hook is not None:
            step_hook(i)
        p.stepSimulation()
        if i % every == 0:
            frames.append(render_rgb(view, proj, w, h, prefer_hardware=prefer_hardware))
    return frames


def ensure_artifacts_dir() -> str:
    out_dir = os.path.abspath("./artifacts")
    os.makedirs(out_dir, exist_ok=True)
    return out_dir


def save_apng(path: str, frames: List[np.ndarray], delay_ms: int = 20):
    if write_apng is None:
        raise RuntimeError("numpngw no está instalado. Instala numpngw o usa GIF.")
    write_apng(path, frames, delay=delay_ms)


def save_gif(path: str, frames: List[np.ndarray], fps: int = 30):
    if imageio is None:
        raise RuntimeError("imageio no está instalado. Instala imageio para guardar GIF.")
    imageio.mimsave(path, frames, fps=fps)


# -----------------------
# Demos
# -----------------------

def demo_01_box_fall(mode: str, record: bool, prefer_hardware=False):
    reset_world()
    p.loadURDF("plane.urdf")

    box_half_extents = [0.08, 0.08, 0.08]
    col = p.createCollisionShape(p.GEOM_BOX, halfExtents=box_half_extents)
    vis = p.createVisualShape(p.GEOM_BOX, halfExtents=box_half_extents, rgbaColor=[0.2, 0.6, 0.9, 1.0])
    box = p.createMultiBody(
        baseMass=1.0,
        baseCollisionShapeIndex=col,
        baseVisualShapeIndex=vis,
        basePosition=[0, 0, 1.0],
        baseOrientation=p.getQuaternionFromEuler([0, 0, 0]),
    )
    p.changeDynamics(box, -1, lateralFriction=0.8, restitution=0.1)

    if mode.upper() == "GUI":
        print("[01] Observa la caída y colisión en la ventana PyBullet.")
        simulate(steps=480, realtime=True)
    else:
        view, proj, W, H = setup_camera()
        frames = simulate_and_record(steps=480, view=view, proj=proj, w=W, h=H, every=2, prefer_hardware=prefer_hardware)
        if record:
            out_dir = ensure_artifacts_dir()
            out_path = os.path.join(out_dir, "01_caida_caja.apng")
            save_apng(out_path, frames, delay_ms=20)
            print("[01] Guardado:", out_path)

    pos, orn = p.getBasePositionAndOrientation(box)
    lin_vel, ang_vel = p.getBaseVelocity(box)
    euler = p.getEulerFromQuaternion(orn)

    print("[01] Posición (x,y,z):", np.round(pos, 4))
    print("[01] Orientación Euler (rad):", np.round(euler, 4))
    print("[01] Velocidad lineal:", np.round(lin_vel, 4))
    print("[01] Velocidad angular:", np.round(ang_vel, 4))


def demo_02_ramp_friction(mode: str, record: bool, prefer_hardware=False):
    def make_ramp(angle_deg=25, pos=(0, 0, 0)):
        return p.loadURDF(
            "plane.urdf",
            basePosition=list(pos),
            baseOrientation=p.getQuaternionFromEuler([0, math.radians(angle_deg), 0]),
        )

    def drop_box(x=0, y=0, z=0.6, friction=0.3):
        col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.07, 0.07, 0.07])
        vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.07, 0.07, 0.07], rgbaColor=[0.9, 0.4, 0.2, 1.0])
        b = p.createMultiBody(1.0, col, vis, [x, y, z], [0, 0, 0, 1])
        p.changeDynamics(b, -1, lateralFriction=friction, restitution=0.0)
        return b

    reset_world()
    make_ramp()
    drop_box(x=0.00, y=0, z=0.7, friction=0.05)
    drop_box(x=0.25, y=0, z=0.7, friction=0.90)

    if mode.upper() == "GUI":
        p.resetDebugVisualizerCamera(2.2, 35, -30, [0.2, 0.0, 0.2])
        print("[02] Observa resbalamiento (baja fricción) vs casi estático (alta fricción).")
        simulate(steps=600, realtime=True)
    else:
        view, proj, W, H = setup_camera(distance=2.2, yaw=35, pitch=-30, target=(0.2, 0.0, 0.2), w=720, h=400)
        frames = simulate_and_record(600, view, proj, W, H, every=2, prefer_hardware=prefer_hardware)
        if record:
            out_dir = ensure_artifacts_dir()
            out_path = os.path.join(out_dir, "02_rampa_friccion.apng")
            save_apng(out_path, frames, delay_ms=20)
            print("[02] Guardado:", out_path)


def demo_03_kuka_joints(mode: str, record: bool, prefer_hardware=False):
    reset_world()
    p.loadURDF("plane.urdf")
    kuka = p.loadURDF("kuka_iiwa/model.urdf", basePosition=[0, 0, 0], useFixedBase=True)

    num_joints = p.getNumJoints(kuka)
    rows = []
    for j in range(num_joints):
        info = p.getJointInfo(kuka, j)
        rows.append((j, info[1].decode("utf-8"), int(info[2]), float(info[8]), float(info[9])))

    if pd is not None:
        print(pd.DataFrame(rows, columns=["jointIndex", "name", "type", "lowerLimit", "upperLimit"]))
    else:
        print("[03] (pandas no instalado) joints:", rows)

    target = [0.0, 0.6, 0.0, -1.2, 0.0, 1.0, 0.3][:num_joints]

    def hook(i):
        alpha = min(1.0, i / 240)
        for j in range(num_joints):
            curr = p.getJointState(kuka, j)[0]
            des = (1 - alpha) * curr + alpha * target[j]
            p.setJointMotorControl2(kuka, j, p.POSITION_CONTROL, targetPosition=des, force=200)

    if mode.upper() == "GUI":
        p.resetDebugVisualizerCamera(2.0, 50, -25, [0.0, 0.0, 0.5])
        print("[03] Observa control de posición hacia una postura objetivo.")
        simulate(steps=480, step_hook=hook, realtime=True)
    else:
        view, proj, W, H = setup_camera(distance=2.0, yaw=50, pitch=-25, target=(0, 0, 0.5), w=720, h=400)
        frames = simulate_and_record(480, view, proj, W, H, step_hook=hook, every=2, prefer_hardware=prefer_hardware)
        if record:
            out_dir = ensure_artifacts_dir()
            out_path = os.path.join(out_dir, "03_kuka_control_pos.apng")
            save_apng(out_path, frames, delay_ms=20)
            print("[03] Guardado:", out_path)


def demo_04_kuka_ik(mode: str, record: bool, prefer_hardware=False):
    reset_world()
    p.loadURDF("plane.urdf")
    kuka = p.loadURDF("kuka_iiwa/model.urdf", basePosition=[0, 0, 0], useFixedBase=True)
    num_joints = p.getNumJoints(kuka)
    end_effector = num_joints - 1

    center = np.array([0.5, 0.0, 0.5])
    radius = 0.15

    def hook(i):
        t = i / 240.0
        target_pos = (center + radius * np.array([math.cos(t), math.sin(t), 0.0])).tolist()
        target_orn = p.getQuaternionFromEuler([0, math.pi, 0])
        q = p.calculateInverseKinematics(kuka, end_effector, target_pos, target_orn, maxNumIterations=50)
        for j in range(num_joints):
            p.setJointMotorControl2(kuka, j, p.POSITION_CONTROL, targetPosition=q[j], force=200)

    if mode.upper() == "GUI":
        p.resetDebugVisualizerCamera(2.0, 50, -25, [0.0, 0.0, 0.5])
        print("[04] Observa trayectoria circular del efector final (IK).")
        simulate(steps=720, step_hook=hook, realtime=True)
    else:
        view, proj, W, H = setup_camera(distance=2.0, yaw=50, pitch=-25, target=(0, 0, 0.5), w=720, h=400)
        frames = simulate_and_record(720, view, proj, W, H, step_hook=hook, every=2, prefer_hardware=prefer_hardware)
        if record:
            out_dir = ensure_artifacts_dir()
            out_path = os.path.join(out_dir, "04_kuka_ik.apng")
            save_apng(out_path, frames, delay_ms=20)
            print("[04] Guardado:", out_path)


def demo_05_hinge_door_multibody(mode: str, record: bool, prefer_hardware=False):
    reset_world()
    p.loadURDF("plane.urdf")

    post_half = [0.05, 0.05, 0.30]
    panel_half = [0.25, 0.02, 0.25]

    post_col = p.createCollisionShape(p.GEOM_BOX, halfExtents=post_half)
    post_vis = p.createVisualShape(p.GEOM_BOX, halfExtents=post_half)
    panel_col = p.createCollisionShape(p.GEOM_BOX, halfExtents=panel_half)
    panel_vis = p.createVisualShape(p.GEOM_BOX, halfExtents=panel_half)

    post_base_pos = [0.0, 0.0, 0.3]
    link_com_rel_to_post = [0.25, 0.0, -0.05]

    door = p.createMultiBody(
        baseMass=0.0,
        baseCollisionShapeIndex=post_col,
        baseVisualShapeIndex=post_vis,
        basePosition=post_base_pos,
        baseOrientation=[0, 0, 0, 1],
        linkMasses=[1.5],
        linkCollisionShapeIndices=[panel_col],
        linkVisualShapeIndices=[panel_vis],
        linkPositions=[link_com_rel_to_post],
        linkOrientations=[[0, 0, 0, 1]],
        linkInertialFramePositions=[[0, 0, 0]],
        linkInertialFrameOrientations=[[0, 0, 0, 1]],
        linkParentIndices=[0],
        linkJointTypes=[p.JOINT_REVOLUTE],
        linkJointAxis=[[0, 0, 1]],
    )

    p.setJointMotorControl2(door, 0, p.VELOCITY_CONTROL, force=0)
    p.changeDynamics(door, 0, lateralFriction=0.6)

    def hook(_i):
        p.applyExternalForce(
            objectUniqueId=door,
            linkIndex=0,
            forceObj=[0, 30, 0],
            posObj=[0.5, 0.0, 0.25],
            flags=p.WORLD_FRAME,
        )

    if mode.upper() == "GUI":
        p.resetDebugVisualizerCamera(1.8, 60, -20, [0.2, 0.0, 0.25])
        print("[05] Observa la puerta con bisagra y el empuje.")
        simulate(steps=240, step_hook=hook, realtime=True)
    else:
        view, proj, W, H = setup_camera(distance=1.8, yaw=60, pitch=-20, target=(0.2, 0.0, 0.25), w=720, h=400)
        frames = simulate_and_record(240, view, proj, W, H, step_hook=hook, every=1, prefer_hardware=prefer_hardware)
        if record:
            out_dir = ensure_artifacts_dir()
            out_path = os.path.join(out_dir, "05_puerta_bisagra.apng")
            save_apng(out_path, frames, delay_ms=20)
            print("[05] Guardado:", out_path)


def demo_06_showcase_push_to_goal(mode: str, record: bool, prefer_hardware=False):
    reset_world()
    p.loadURDF("plane.urdf")

    kuka = p.loadURDF("kuka_iiwa/model.urdf", basePosition=[0, 0, 0], useFixedBase=True)
    num_joints = p.getNumJoints(kuka)
    end_effector = num_joints - 1

    obj_col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.04, 0.04, 0.04])
    obj_vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.04, 0.04, 0.04], rgbaColor=[0.9, 0.2, 0.2, 1])
    obj = p.createMultiBody(0.8, obj_col, obj_vis, [0.65, 0.0, 0.04])

    goal_vis = p.createVisualShape(p.GEOM_SPHERE, radius=0.03, rgbaColor=[0.2, 0.2, 0.9, 1])
    p.createMultiBody(0, -1, goal_vis, [0.65, 0.25, 0.03])
    goal_pos = np.array([0.65, 0.25, 0.03])

    start_push = np.array([0.62, -0.12, 0.10])
    end_push = np.array([0.62, 0.22, 0.10])

    def hook(i):
        if i < 240:
            alpha = i / 240
            target_pos = (1 - alpha) * start_push + alpha * start_push
        else:
            alpha = min(1.0, (i - 240) / 480)
            target_pos = (1 - alpha) * start_push + alpha * end_push

        target_orn = p.getQuaternionFromEuler([0, math.pi, 0])
        q = p.calculateInverseKinematics(kuka, end_effector, target_pos.tolist(), target_orn, maxNumIterations=60)
        for j in range(num_joints):
            p.setJointMotorControl2(kuka, j, p.POSITION_CONTROL, targetPosition=q[j], force=250)

    if mode.upper() == "GUI":
        p.resetDebugVisualizerCamera(2.2, 50, -28, [0.55, 0.1, 0.25])
        print("[06] Observa KUKA empujando el cubo hacia la meta.")
        simulate(steps=900, step_hook=hook, realtime=True)
    else:
        view, proj, W, H = setup_camera(distance=2.2, yaw=50, pitch=-28, target=(0.55, 0.1, 0.25), w=900, h=500)
        frames = simulate_and_record(900, view, proj, W, H, step_hook=hook, every=2, prefer_hardware=prefer_hardware)
        if record:
            out_dir = ensure_artifacts_dir()
            out_path = os.path.join(out_dir, "06_showcase_empuje.apng")
            save_apng(out_path, frames, delay_ms=20)
            print("[06] Guardado:", out_path)

    obj_pos = np.array(p.getBasePositionAndOrientation(obj)[0])
    dist = float(np.linalg.norm(obj_pos[:2] - goal_pos[:2]))
    print("[06] Distancia final (plano XY) del objeto a la meta:", round(dist, 4))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=["GUI", "DIRECT"], default="GUI", help="GUI (local) o DIRECT (headless).")
    parser.add_argument("--record", action="store_true", help="Guarda animaciones en ./artifacts (útil en DIRECT).")
    parser.add_argument("--prefer-hardware", action="store_true", help="Intenta renderer hardware (depende de tu sistema).")
    parser.add_argument("--only", type=str, default="", help="Ejecuta solo una demo: 01,02,03,04,05,06")
    args = parser.parse_args()

    cid = connect(args.mode)
    print("Conectado. client_id =", cid)

    demos = {
        "01": demo_01_box_fall,
        "02": demo_02_ramp_friction,
        "03": demo_03_kuka_joints,
        "04": demo_04_kuka_ik,
        "05": demo_05_hinge_door_multibody,
        "06": demo_06_showcase_push_to_goal,
    }

    try:
        if args.only:
            demos[args.only](args.mode, args.record, prefer_hardware=args.prefer_hardware)
        else:
            for key in ["01", "02", "03", "04", "05", "06"]:
                demos[key](args.mode, args.record, prefer_hardware=args.prefer_hardware)
                if args.mode.upper() == "GUI":
                    time.sleep(0.6)
    finally:
        if p.isConnected():
            p.disconnect()


if __name__ == "__main__":
    main()
