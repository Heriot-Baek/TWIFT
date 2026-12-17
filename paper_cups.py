"""Build a paper cup with spring-loaded walls for a gentle lifting task."""

import math

import mujoco
import numpy as np


CUP_SIDES = 12
CUP_HEIGHT = 0.077
CUP_BOTTOM_RADIUS = 0.023
CUP_RIM_RADIUS = 0.035
WALL_THICKNESS = 0.0014
PLATFORM_TOP = 0.622
PICKUP_XY = (0.625, 0.212)
PICKUP_COLOR = (0.26, 0.72, 0.67, 1)
RIM_COLOR = (0.96, 0.92, 0.83, 1)
CREASE_COLOR = (0.84, 0.27, 0.21, 1)
LIFT_HEIGHT = 0.08
LIFT_HOLD = 0.5
RESULT_LABELS = {
    "running": "",
    "crushed": "Cup crushed - press R to retry",
    "lifted": "Cup lifted",
    "dropped": "Cup dropped - press R to retry",
}


def wall_mesh(arena, name, low, high, thickness):
    half_sector = math.pi / CUP_SIDES
    vertices = []
    for z in (low, high):
        radius = CUP_BOTTOM_RADIUS + (CUP_RIM_RADIUS - CUP_BOTTOM_RADIUS) * z / CUP_HEIGHT
        for r, angle in ((radius, -half_sector), (radius, half_sector),
                         (radius - thickness, half_sector), (radius - thickness, -half_sector)):
            vertices.extend((r * math.cos(angle), r * math.sin(angle), z))
    # Six faces of a solid sector. The assembled sectors leave the mouth open.
    faces = (0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4,
             1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7)
    arena.add_mesh(name=name, uservert=vertices, userface=faces)


def add_paper_cup(arena):
    wall_mesh(arena, "cup_wall", 0, CUP_HEIGHT, WALL_THICKNESS)
    wall_mesh(arena, "cup_rim", CUP_HEIGHT - 0.004, CUP_HEIGHT + 0.0005, 0.0024)
    arena.worldbody.add_geom(name="cup_stand", type=mujoco.mjtGeom.mjGEOM_BOX,
                             pos=[*PICKUP_XY, PLATFORM_TOP / 2 - 0.01], size=[0.048, 0.048, PLATFORM_TOP / 2 - 0.01],
                             rgba=[0.19, 0.24, 0.30, 1])
    arena.worldbody.add_geom(name="cup_tray", type=mujoco.mjtGeom.mjGEOM_BOX,
                             pos=[*PICKUP_XY, PLATFORM_TOP - 0.01], size=[0.058, 0.058, 0.01],
                             rgba=[0.21, 0.55, 0.50, 1])
    cup = arena.worldbody.add_body(name="target", pos=[*PICKUP_XY, PLATFORM_TOP + 0.0004])
    cup.add_freejoint()
    cup.add_geom(name="cup_base", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                 pos=[0, 0, 0.001], size=[CUP_BOTTOM_RADIUS, 0.001, 0],
                 mass=0.004, rgba=PICKUP_COLOR, friction=[0.65, 0.006, 0.0004],
                 contype=2, conaffinity=1, condim=4)
    for side in range(CUP_SIDES):
        angle = 2 * math.pi * side / CUP_SIDES
        wall = cup.add_body(name=f"cup_wall_{side}", quat=[math.cos(angle / 2), 0, 0, math.sin(angle / 2)])
        wall.add_joint(name=f"cup_deflection_{side}", type=mujoco.mjtJoint.mjJNT_SLIDE,
                       axis=[-1, 0, 0], range=[-0.001, 0.015], limited=True,
                       stiffness=360, damping=1.8, armature=0.002)
        wall.add_geom(name=f"cup_panel_{side}", type=mujoco.mjtGeom.mjGEOM_MESH, meshname="cup_wall",
                      mass=0.0005, rgba=PICKUP_COLOR, friction=[0.85, 0.008, 0.0006], condim=4,
                      contype=2, conaffinity=1, solref=[0.006, 1])
        wall.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname="cup_rim", mass=0,
                      rgba=RIM_COLOR, contype=0, conaffinity=0)


class CupTrial:
    def __init__(self, model, data):
        self.model = model
        self.data = data
        self.cup = model.body("target").id
        self.wall_qpos = np.array([model.joint(f"cup_deflection_{i}").qposadr[0] for i in range(CUP_SIDES)])
        self.wall_geoms = [model.geom(f"cup_panel_{side}").id for side in range(CUP_SIDES)]
        self.contact_geoms = {model.geom("cup_base").id, *self.wall_geoms}
        self.reset()

    @property
    def height(self):
        return max(0., self.data.xpos[self.cup, 2] - PLATFORM_TOP)

    @property
    def result(self):
        return RESULT_LABELS[self.outcome]

    def reset(self):
        self.model.qpos_spring[self.wall_qpos] = 0
        self.model.geom_rgba[self.wall_geoms] = PICKUP_COLOR
        self.outcome = "running"
        self.crush_time = 0.
        self.lift_time = 0.

    def update(self, forces, dt):
        if self.outcome != "running":
            return

        # A sustained inward displacement creases the paper and shifts its resting shape.
        inward = self.data.qpos[self.wall_qpos]
        self.crush_time = self.crush_time + dt if inward.max() >= 0.004 else 0.
        if self.crush_time >= 0.06:
            creased = inward >= 0.0025
            self.model.qpos_spring[self.wall_qpos] = np.where(creased, np.minimum(inward + 0.003, 0.012), 0.)
            self.model.geom_rgba[self.wall_geoms] = CREASE_COLOR
            self.outcome = "crushed"
        else:
            height = self.data.xpos[self.cup, 2] - PLATFORM_TOP
            holding = min(forces) > 0.05
            upright = self.data.xmat[self.cup, 8]
            self.lift_time = self.lift_time + dt if height >= LIFT_HEIGHT and holding and upright > 0.8 else 0.
            if self.lift_time >= LIFT_HOLD:
                self.outcome = "lifted"
            elif height < -0.025 or (height < 0.014 and upright < 0.55):
                self.outcome = "dropped"
