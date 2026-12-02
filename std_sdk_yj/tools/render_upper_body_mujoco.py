#!/usr/bin/env python3
"""Render CR1 Standard upper-body gestures with its own 21-DOF MuJoCo XML."""

import argparse
import math
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_XML = ROOT / "simulation/mujoco/standard/DR02_std.xml"
DEFAULT_OUTPUT = ROOT / "docs/assets/mujoco"

JOINT_NAMES = [
    "waist_z_joint",
    "left_shoulder_y_joint",
    "left_shoulder_x_joint",
    "left_shoulder_z_joint",
    "left_elbow_joint",
    "right_shoulder_y_joint",
    "right_shoulder_x_joint",
    "right_shoulder_z_joint",
    "right_elbow_joint",
    "left_hip_y_joint",
    "left_hip_x_joint",
    "left_hip_z_joint",
    "left_knee_joint",
    "left_ankle_y_joint",
    "left_ankle_x_joint",
    "right_hip_y_joint",
    "right_hip_x_joint",
    "right_hip_z_joint",
    "right_knee_joint",
    "right_ankle_y_joint",
    "right_ankle_x_joint",
]

LOWER_BODY = [
    -0.2,
    0.0,
    0.0,
    0.4,
    -0.2,
    0.0,
    -0.2,
    0.0,
    0.0,
    0.4,
    -0.2,
    0.0,
]

LEFT_LOWERED = np.array([0.0, 0.22, 0.0, 1.2])
RIGHT_LOWERED = np.array([0.0, -0.22, 0.0, 1.2])
LEFT_GESTURE = np.deg2rad([-27.0, 11.0, 11.0, 15.0])
RIGHT_PLEASE2 = np.deg2rad([-20.0, -21.0, -45.0, 40.0])
LEFT_PLEASE2 = np.deg2rad([-31.0, -4.0, -42.0, 51.0])
RIGHT_PLEASE = np.deg2rad([-18.0, -10.0, 37.0, 9.0])
LEFT_PLEASE = np.deg2rad([-27.0, 24.0, 36.0, 62.0])


def quintic(t):
    t = np.clip(t, 0.0, 1.0)
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0)


def arm_pose(start, target, elapsed):
    if elapsed <= 0:
        return start.copy()
    if elapsed >= 3.0:
        return target.copy()
    return start + quintic(elapsed / 3.0) * (target - start)


def talking_pose(start, target, elapsed, yaw_center, yaw_sign):
    pose = arm_pose(start, target, elapsed)
    swing = elapsed - 3.0
    if swing <= 0:
        return pose
    wave = math.sin(2.0 * math.pi * swing / 8.0)
    ramp = min(swing / 0.5, 1.0)
    envelope = quintic(ramp)
    pose[2] = (1.0 - envelope) * pose[2] + envelope * math.radians(
        yaw_center + yaw_sign * 15.0 * wave
    )
    pose[3] = (1.0 - envelope) * pose[3] + envelope * math.radians(
        -2.5 + 12.5 * wave
    )
    return pose


def segment(start, target, elapsed, begin, end):
    if elapsed <= begin:
        return start.copy()
    if elapsed >= end:
        return target.copy()
    return start + quintic((elapsed - begin) / (end - begin)) * (target - start)


def right_salute(elapsed):
    chest = np.deg2rad([-10.0, -40.0, 20.0, -20.0])
    lift = np.deg2rad([-20.0, -75.0, -15.0, -30.0])
    salute = np.deg2rad([-22.0, -100.0, -63.0, -35.0])
    if elapsed < 1.2:
        return segment(RIGHT_LOWERED, chest, elapsed, 0.0, 1.2)
    if elapsed < 2.2:
        return segment(chest, lift, elapsed, 1.2, 2.2)
    return segment(lift, salute, elapsed, 2.2, 3.0)


def gesture_poses(name, elapsed):
    if name == "talking":
        left = talking_pose(
            LEFT_LOWERED,
            np.deg2rad([-15.0, 10.0, 0.0, 0.0]),
            elapsed,
            15.0,
            -1.0,
        )
        right = talking_pose(
            RIGHT_LOWERED,
            np.deg2rad([-15.0, -10.0, 0.0, 0.0]),
            elapsed,
            -15.0,
            1.0,
        )
        return left, right
    if name == "welcome":
        return (
            arm_pose(LEFT_LOWERED, LEFT_PLEASE2, elapsed),
            arm_pose(RIGHT_LOWERED, RIGHT_PLEASE2, elapsed),
        )
    if name == "salute_right":
        return LEFT_LOWERED.copy(), right_salute(elapsed)
    if name == "salute_left":
        return arm_pose(LEFT_LOWERED, LEFT_GESTURE, elapsed), RIGHT_LOWERED.copy()
    if name == "please":
        return (
            arm_pose(LEFT_LOWERED, LEFT_PLEASE, elapsed),
            arm_pose(RIGHT_LOWERED, RIGHT_PLEASE, elapsed),
        )
    raise ValueError(name)


def set_visuals(model):
    model.light_diffuse[:] = [0.95, 0.95, 0.95]
    model.light_ambient[:] = [0.24, 0.27, 0.32]
    arm_colors = {
        "left": np.array([0.08, 0.57, 0.74, 1.0]),
        "right": np.array([0.94, 0.48, 0.08, 1.0]),
    }
    for side, rgba in arm_colors.items():
        names = (
            f"{side}_shoulder_y_link_mat",
            f"{side}_shoulder_x_link_mat",
            f"{side}_shoulder_z_link_mat",
            f"{side}_elbow_link_mat",
        )
        for name in names:
            material = mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_MATERIAL, name
            )
            model.mat_rgba[material] = rgba
            model.mat_specular[material] = 0.15
            model.mat_roughness[material] = 0.55

    ground = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_TEXTURE, "groundplane"
    )
    ground_material = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_MATERIAL, "groundplane"
    )
    model.mat_texrepeat[ground_material] = [2.0, 2.0]
    texture_defs = [
        (ground, "checker"),
        (
            next(
                index
                for index in range(model.ntex)
                if int(model.tex_type[index])
                == int(mujoco.mjtTexture.mjTEXTURE_SKYBOX)
            ),
            "gradient",
        ),
    ]
    for texture, kind in texture_defs:
        width = int(model.tex_width[texture])
        height = int(model.tex_height[texture])
        channels = int(model.tex_nchannel[texture])
        offset = int(model.tex_adr[texture])
        size = width * height * channels
        image = model.tex_data[offset : offset + size].reshape(
            height, width, channels
        )
        if kind == "checker":
            first = np.array([0.50, 0.55, 0.61])
            second = np.array([0.78, 0.82, 0.88])
            if image.dtype == np.uint8:
                first = np.round(first * 255.0).astype(np.uint8)
                second = np.round(second * 255.0).astype(np.uint8)
            rows = np.arange(height)[:, None]
            cols = np.arange(width)[None, :]
            checker = ((rows // (height // 4)) + (cols // (width // 4))) % 2
            image[:] = np.where(checker[..., None] > 0, second, first)
        else:
            first = np.array([0.20, 0.27, 0.35])
            second = np.array([0.58, 0.66, 0.74])
            if image.dtype == np.uint8:
                first = np.round(first * 255.0).astype(np.uint8)
                second = np.round(second * 255.0).astype(np.uint8)
            blend = np.linspace(1.0, 0.0, height)[:, None, None]
            image[:] = first * blend + second * (1.0 - blend)


def visual_ground_offset(model, left_arm, right_arm):
    data = mujoco.MjData(model)
    data.qpos[:] = base_qpos(model, left_arm, right_arm, base_z=0.0)
    mujoco.mj_forward(model, data)
    ankle_bodies = {
        mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, "left_ankle_x_link"
        ),
        mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, "right_ankle_x_link"
        ),
    }
    minimum = 0.0
    for geom in range(model.ngeom):
        if model.geom_group[geom] != 1:
            continue
        if model.geom_bodyid[geom] not in ankle_bodies:
            continue
        aabb = model.geom_aabb[geom]
        corners = np.array(
            [
                [aabb[i], aabb[j], aabb[k]]
                for i in (0, 1)
                for j in (2, 3)
                for k in (4, 5)
            ]
        )
        world = (
            data.geom_xmat[geom].reshape(3, 3) @ corners.T
        ).T + data.geom_xpos[geom]
        minimum = min(minimum, float(world[:, 2].min()))
    return -minimum


def base_qpos(model, left_arm, right_arm, base_z):
    qpos = np.zeros(model.nq)
    qpos[2] = base_z
    qpos[3] = 1.0
    values = [
        0.0,
        *left_arm,
        *right_arm,
        *LOWER_BODY,
    ]
    for name, value in zip(JOINT_NAMES, values):
        joint_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_JOINT, name
        )
        qpos[model.jnt_qposadr[joint_id]] = value
    return qpos


def render_gesture(model, renderer, name, output):
    duration = 7.2 if name == "talking" else 3.8
    frame_count = int(duration * 20)
    data = mujoco.MjData(model)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0.0, 0.0, 0.95]
    camera.distance = 3.4
    camera.azimuth = 145
    camera.elevation = -30

    scene_option = mujoco.MjvOption()
    scene_option.geomgroup[:] = 0
    scene_option.geomgroup[0] = 1
    scene_option.geomgroup[1] = 1
    base_z = visual_ground_offset(model, LEFT_LOWERED, RIGHT_LOWERED)

    frames = []
    for frame in range(frame_count):
        elapsed = frame / 20.0
        left_arm, right_arm = gesture_poses(name, elapsed)
        data.qpos[:] = base_qpos(
            model, left_arm, right_arm, base_z
        )
        mujoco.mj_forward(model, data)
        renderer.update_scene(data, camera=camera, scene_option=scene_option)
        frames.append(Image.fromarray(renderer.render()))

    frames[0].save(
        output,
        save_all=True,
        append_images=frames[1:],
        duration=50,
        loop=0,
        format="WEBP",
        quality=78,
        method=4,
    )
    print(f"{name}: {output} ({len(frames)} frames)")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--xml", type=Path, default=DEFAULT_XML)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    model = mujoco.MjModel.from_xml_path(str(args.xml))
    set_visuals(model)
    renderer = mujoco.Renderer(model, height=480, width=640)
    try:
        for name in ("talking", "welcome", "salute_right", "salute_left", "please"):
            render_gesture(
                model,
                renderer,
                name,
                args.output / f"upper_{name}.webp",
            )
    finally:
        renderer.close()


if __name__ == "__main__":
    main()
