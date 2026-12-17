"""UR5e and 2F-85 teleoperation in a MuJoCo tabletop scene."""

import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from threading import Event, Lock
from contextlib import ExitStack, nullcontext
from pathlib import Path
import time

import mujoco
import numpy as np

from leader import CalibratedJoints, Leader
from paper_cups import CupTrial, add_paper_cup


HERE = Path(__file__).resolve().parent
ARM_ACTUATORS = ("shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3")
# GELLO encoder order from the calibration file, indexed in UR5e actuator order.
# The selected wrist mapping routes channels 6 and 5 to wrist_2 and wrist_3.
LEADER_INDICES = np.array([0, 1, 2, 3, 5, 4])
JOINT_TARGET_SIGNS = np.ones(len(ARM_ACTUATORS))
JOINT_TARGET_SIGNS[ARM_ACTUATORS.index("wrist_3")] = -1
JOINT_TARGET_OFFSETS = np.zeros(len(ARM_ACTUATORS))
JOINT_TARGET_OFFSETS[ARM_ACTUATORS.index("shoulder_pan")] = -np.pi / 4
JOINT_TARGET_OFFSETS[ARM_ACTUATORS.index("wrist_1")] = -np.pi / 2
# Demo pose places the pinch site in front of the target block.
HOME = np.array([-2.904924, -1.619996, 1.949498, -3.471095, -1.807465, -np.pi])
# UR5e targets captured from the live GELLO pose for the paper cup task.
CUP_HOME = np.deg2rad([-175.2, -86.7, 86.5, -183.3, -93.9, 5.8])
# Nominal GELLO/UR calibration pose for encoder unwrapping and wrist zero alignment.
ANGLE_REFERENCE = np.deg2rad([-135, -90, 90, -90, -90, 0])
# Target center is 0.15 m along world X and 0.15 m below the recorded TCP.
TOWER_XY = np.array([0.76470, 0.21233])
TOWER_RISE = 0.50519
BLOCK_LENGTH = 0.075
BLOCK_WIDTH = 0.0246
BLOCK_HEIGHT = 0.015
LEVELS = 12
TARGET = (8, 1)
TARGET_OFFSET = 0.031
TARGET_CLEARANCE = 0.0008
CONTROL_PERIOD = 0.01


def build_model(task="jenga") -> mujoco.MjModel:
    arena = mujoco.MjSpec.from_file(str(HERE / "scene.xml"))
    if task == "cups":
        arena.delete(arena.geom("tower_base"))
        arena.delete(arena.geom("tower_support"))
        add_paper_cup(arena)
    else:
        add_tower(arena)
    add_robot(arena)
    return arena.compile()


def add_robot(arena):
    arm = mujoco.MjSpec.from_file(str(HERE / "models/ur5e/ur5e.xml"))
    hand = mujoco.MjSpec.from_file(str(HERE / "models/2f85/2f85.xml"))
    arm.delete(arm.keys[0])
    # Look just past the pinch point so the gripper enters the image from below.
    wrist_position = np.array([0.095, 0., 0.045])
    wrist_forward = hand.site("pinch").pos + [0., 0., 0.025] - wrist_position
    wrist_forward /= np.linalg.norm(wrist_forward)
    wrist_right = np.array([0., 1., 0.])
    wrist_up = np.cross(wrist_right, wrist_forward)
    wrist_rotation = np.column_stack((wrist_right, wrist_up, -wrist_forward))
    wrist_quat = np.zeros(4)
    mujoco.mju_mat2Quat(wrist_quat, wrist_rotation.ravel())
    hand.body("base").add_camera(name="wrist", pos=wrist_position, quat=wrist_quat, fovy=80)
    for name in ("left_pad1", "left_pad2", "right_pad1", "right_pad2"):
        pad = hand.geom(name)
        pad.friction = [1.3, 0.01, 0.001]
        pad.condim = 4
    arm.attach(hand, prefix="grip_", site=arm.site("attachment_site"))
    arena.attach(arm, prefix="arm_", frame=arena.worldbody.add_frame(pos=[0, 0, 0.13]))


def add_tower(arena):
    platform = arena.geom("tower_base")
    tower_shift = TOWER_XY - platform.pos[:2]
    platform.pos[:2] = TOWER_XY
    platform.pos[2] += TOWER_RISE
    tower_bottom = platform.pos[2] + platform.size[2]
    support = arena.geom("tower_support")
    support.pos[:2] += tower_shift
    support.pos[2] = TOWER_RISE / 2
    support.size[2] = TOWER_RISE / 2
    wood = [(0.71, 0.52, 0.31, 1), (0.78, 0.60, 0.39, 1), (0.65, 0.47, 0.29, 1)]
    for layer in range(LEVELS):
        for column in range(3):
            target = (layer, column) == TARGET
            name = "target" if target else f"block_{layer}_{column}"
            lane = (column - 1) * (BLOCK_WIDTH + 0.0004)
            z = tower_bottom + (layer + 0.5) * BLOCK_HEIGHT + 0.00005 * (layer + 1)
            x, y = TOWER_XY + ([lane, 0] if layer % 2 else [0, lane])
            rotation = [1, 0, 0, 0] if layer % 2 == 0 else [2**-0.5, 0, 0, 2**-0.5]
            # A slightly loose target is easier to pull without moving its layer.
            clearance = TARGET_CLEARANCE if target else 0.
            block = arena.worldbody.add_body(name=name, pos=[x - TARGET_OFFSET * target, y, z - clearance / 2],
                                            quat=rotation)
            block.add_freejoint()
            block.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, mass=0.014,
                           size=[BLOCK_LENGTH / 2, BLOCK_WIDTH / 2, (BLOCK_HEIGHT - clearance) / 2],
                           rgba=[0.18, 0.62, 0.43, 1] if target else wood[(layer + column) % 3],
                           friction=[0.32, 0.008, 0.0005], condim=4,
                           solref=[0.007, 1], solimp=[0.95, 0.99, 0.001, 0.5, 2])


class Jenga:
    def __init__(self, task="jenga"):
        self.home = CUP_HOME if task == "cups" else HOME
        self.model = build_model(task)
        self.data = mujoco.MjData(self.model)
        self.arm = np.array([self.model.actuator(f"arm_{n}").id for n in ARM_ACTUATORS])
        self.fingers = self.model.actuator("arm_grip_fingers_actuator").id
        self.joints = self.model.actuator_trnid[self.arm, 0]
        self.qpos = self.model.jnt_qposadr[self.joints]
        self.limits = self.model.actuator_ctrlrange[self.arm]
        self.target_body = self.model.body("target").id
        self.cups = CupTrial(self.model, self.data) if task == "cups" else None
        if self.cups is None:
            self.blocks = np.array([i for i in range(self.model.nbody)
                                    if self.model.body(i).name.startswith("block_")])
            self.target_geom = self.model.geom("target").id
        self.pad_sets = tuple({self.model.geom(f"arm_grip_{side}_pad{i}").id for i in (1, 2)}
                              for side in ("left", "right"))
        # Compile pad/object routing once. The extra row and column ignore
        # non-geom contacts (-1) in either order.
        ngeom = self.model.ngeom
        self.force_channel = np.full((ngeom + 1, ngeom + 1), -1, dtype=np.int8)
        objects = (list(self.cups.contact_geoms) if self.cups is not None else
                   [i for i in range(ngeom) if not self.model.geom(i).name.startswith("arm_")])
        for channel, pads in enumerate(self.pad_sets):
            for pad in pads:
                self.force_channel[pad, objects] = self.force_channel[objects, pad] = channel
        self.contact_wrench = np.zeros(6)
        self.forces = [0., 0.]
        self.steps_per_frame = round(CONTROL_PERIOD / self.model.opt.timestep)
        self.reset()

    def reset(self, arm: np.ndarray | None = None):
        if arm is None:
            arm = self.home
        if self.cups is not None:
            self.cups.reset()
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self.qpos] = arm
        self.data.ctrl[self.arm] = arm
        mujoco.mj_forward(self.model, self.data)
        mujoco.mj_step(self.model, self.data, nstep=250)
        if self.cups is None:
            self.block_start = self.data.xpos[self.blocks].copy()
        self.forces = self.finger_forces()
        self.stable_time = 0.
        self.extracted = False

    def step(self, arm: np.ndarray, closure: float):
        current = self.data.ctrl[self.arm]
        delta = np.clip(arm - current, -0.022, 0.022)
        self.data.ctrl[self.arm] = np.clip(current + delta, self.limits[:, 0], self.limits[:, 1])
        grip_delta = 255 * closure - self.data.ctrl[self.fingers]
        self.data.ctrl[self.fingers] += np.clip(grip_delta, -9, 9)
        mujoco.mj_step(self.model, self.data, nstep=self.steps_per_frame)
        if self.cups is not None:
            self.forces = self.finger_forces()
            self.cups.update(self.forces, CONTROL_PERIOD)
        else:
            self.check_extraction()

    def check_extraction(self):
        if self.extracted:
            return
        target_pos = self.data.xpos[self.target_body]
        target_half_width_x = np.dot(np.abs(self.data.geom_xmat[self.target_geom, :3]),
                                     self.model.geom_size[self.target_geom])
        footprint_left = TOWER_XY[0] - BLOCK_LENGTH / 2
        outside = target_pos[0] + target_half_width_x < footprint_left - 0.007
        if outside and np.max(np.linalg.norm(self.data.xpos[self.blocks] - self.block_start, axis=1)) < 0.035:
            touching = set()
            for contact in self.data.contact:
                a, b = contact.geom
                if a == self.target_geom:
                    touching.add(b)
                elif b == self.target_geom:
                    touching.add(a)
            held = all(touching & pads for pads in self.pad_sets)
            self.stable_time = self.stable_time + CONTROL_PERIOD if held else 0.
        else:
            self.stable_time = 0.
        if self.stable_time >= 0.5:
            print("SUCCESS: target block extracted, tower upright.", flush=True)
            self.extracted = True

    def finger_forces(self):
        """Return left and right pad normal contact forces in newtons."""
        forces = [0., 0.]
        if not self.data.ncon:
            return forces
        contacts = self.data.contact
        first, second = contacts.geom.T
        channels = self.force_channel[first, second]
        for index in np.flatnonzero((channels >= 0) & (contacts.efc_address >= 0)):
            mujoco.mj_contactForce(self.model, self.data, int(index), self.contact_wrench)
            forces[channels[index]] += max(0., self.contact_wrench[0])
        return forces

    def force_frame(self, managed):
        left, right = self.forces if self.cups is not None else self.finger_forces()
        frame = f"FORCE,{left:.6f},{right:.6f}"
        if not managed:
            return frame
        if self.cups is not None:
            height = f"{self.cups.height:.6f}"
            outcome = self.cups.outcome
        else:
            height = ""
            outcome = "extracted" if self.extracted else "running"
        return f"{frame},{self.data.time:.6f},{height},{outcome}"

    def print_angles(self, reading: np.ndarray, target: np.ndarray) -> None:
        def degrees(joints):
            return np.round(np.rad2deg(joints), 1).tolist()

        tcp = self.data.site("arm_grip_pinch").xpos
        target_position = self.data.xpos[self.target_body]
        delta_cm = (target_position - tcp) * 100
        print(f"GELLO calibrated (deg) {degrees(reading[:6])}\n"
              f"UR5e target      (deg) {degrees(target)}\n"
              f"UR5e actual      (deg) {degrees(self.data.qpos[self.qpos])}\n"
              f"TCP to target (world cm) X {delta_cm[0]:+.1f} | "
              f"Y {delta_cm[1]:+.1f} | Z {delta_cm[2]:+.1f}", flush=True)


def run(args):
    sim = Jenga(args.task)
    keys = deque()
    if args.headless:
        return control_loop(args, sim, keys, Event(), nullcontext(), None)

    from viewer import Viewer, display
    title = "Paper Cup Lift" if sim.cups is not None else "Jenga"
    instruction = "Lift the cup 8 cm and hold for 0.5 s" if sim.cups is not None else "Pull the green block"
    help_text = f"{instruction}\nSpace: hold/follow  R: reset  J: angles"
    print(f"{instruction}. Space: hold/follow | R: reset | J: angles", flush=True)
    # GLFW and OpenGL stay on the main thread. The worker owns the live
    # physics state. Only the two short scene snapshots share its lock.
    stopped, state_lock = Event(), Lock()
    with display(), Viewer(sim.model, sim.data, keys.append, title=f"GELLO | MuJoCo {title}") as viewer:
        with ThreadPoolExecutor(max_workers=1, thread_name_prefix="gello") as pool:
            worker = pool.submit(control_loop, args, sim, keys, stopped, state_lock, viewer)
            try:
                while viewer.is_running() and not worker.done():
                    start = time.monotonic()
                    viewer.draw(state_lock, help_text=help_text)
                    stopped.wait(max(0, start + .03 - time.monotonic()))
            finally:
                stopped.set()
            worker.result()


def control_loop(args, sim, keys, stopped, state_lock, viewer):
    managed = args.mode_file is not None
    reader = nullcontext() if args.demo or managed else Leader(args.device, args.calibration)
    with reader as gello, ExitStack() as active_reader:
        mapping = CalibratedJoints(
            ANGLE_REFERENCE, sim.limits, JOINT_TARGET_OFFSETS, LEADER_INDICES, JOINT_TARGET_SIGNS,
        )
        reading = None if gello is None else gello.read()
        if reading is not None:
            target = mapping.reset(reading)
            if sim.cups is None:
                with state_lock:
                    sim.reset(target)
            print(f"GELLO ready: IDs {gello.ids}; lever={reading[-1]:.1%} closed", flush=True)
            sim.print_angles(reading, target)
        paused = False
        enabled = not managed
        input_initialized = not managed
        last_reset = None
        deadline = time.monotonic()
        frame = 0
        while not stopped.is_set() and (args.steps is None or frame < args.steps):
            if not input_initialized:
                input_initialized = True
                try:
                    if not args.demo:
                        gello = active_reader.enter_context(Leader(args.device, args.calibration))
                        mapping.reset(gello.read())
                    enabled = True
                    print("SIM,active", flush=True)
                except (OSError, RuntimeError, ValueError) as error:
                    active_reader.close()
                    gello = None
                    print(f"SIM,error,GELLO unavailable: {error}", flush=True)
            try:
                reading = None if gello is None else gello.read()
            except (OSError, RuntimeError) as error:
                if not managed:
                    raise
                active_reader.close()
                gello = reading = None
                enabled = False
                print(f"SIM,error,GELLO disconnected: {error}", flush=True)
            target = sim.home if reading is None else mapping.update(reading)
            while keys:
                key = keys.popleft()
                if not enabled:
                    continue
                if key == ord("R"):
                    with state_lock:
                        sim.reset(sim.data.ctrl[sim.arm].copy() if paused else target)
                elif key == ord(" ") and gello is not None:
                    paused = not paused
                    print("GELLO hold" if paused else "GELLO following", flush=True)
                elif key == ord("J") and reading is not None:
                    sim.print_angles(reading, target)

            reset = None
            if enabled:
                publish = args.force_stream and frame % 2 == 0
                if publish and managed:
                    mode, _, request = args.mode_file.read_text(encoding="ascii").strip().partition(" ")
                    publish = mode == "active"
                    if publish and request and request != last_reset:
                        reset = request
                with state_lock:
                    if reset:
                        # Restore the recorded home pose and open gripper. Send
                        # this settled frame before accepting the next GELLO step.
                        sim.reset()
                        last_reset = reset
                    elif reading is None:
                        sim.step(target, 0.)
                    elif paused:
                        sim.step(sim.data.ctrl[sim.arm], sim.data.ctrl[sim.fingers] / 255)
                    else:
                        sim.step(target, reading[-1])
                if publish:
                    if reset:
                        print(f"SIM,reset,{reset}")
                    print(sim.force_frame(managed), flush=True)
            if viewer is not None and (frame % 3 == 0 or reset):
                status = "GELLO held" if paused else "Demo" if gello is None else "GELLO following"
                if sim.cups is not None:
                    status += "\n" + (sim.cups.result or f"Lift height  {sim.cups.height * 100:.1f} / 8 cm")
                elif sim.extracted:
                    status = "Block extracted"
                if not enabled:
                    status = "GELLO unavailable · select Reconnect on the panel"
                viewer.status = status
            frame += 1
            if managed or viewer is not None or gello is not None:
                deadline = max(deadline + CONTROL_PERIOD, time.monotonic())
                stopped.wait(max(0, deadline - time.monotonic()))
        print(f"Completed {frame} control steps for {args.task}.", flush=True)
        if args.headless and reading is not None:
            sim.print_angles(reading, target)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="/dev/gello-leader")
    parser.add_argument("--calibration", type=Path, default=Path("/root/GELLO_logs/.calibration/leader.json"))
    parser.add_argument("--demo", action="store_true", help="View the scene without connecting a GELLO")
    parser.add_argument("--headless", action="store_true", help="Run without a window")
    parser.add_argument("--steps", type=int, help="Exit after this many control steps")
    parser.add_argument("--force-stream", action="store_true", help="Stream left and right pad forces in newtons")
    parser.add_argument("--mode-file", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--task", choices=("jenga", "cups"), default="jenga")
    args = parser.parse_args()
    if args.steps is not None and args.steps < 1:
        parser.error("--steps must be positive")
    if args.headless and args.steps is None:
        parser.error("--headless requires --steps")
    try:
        run(args)
    except KeyboardInterrupt:
        pass
    except (OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
