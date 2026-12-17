"""Read calibrated encoder positions. This device interface sends no motor writes."""

from pathlib import Path

import numpy as np
from dynamixel_sdk import COMM_SUCCESS, GroupSyncRead, PacketHandler, PortHandler

from gello.agents.gello_agent import PORT_CONFIG_MAP
from gello.utils.control_config import load_calibration, read_calibration


class Leader:
    def __init__(self, device: str, calibration: Path):
        configured_port = read_calibration(calibration)["port"]
        self.config = load_calibration(PORT_CONFIG_MAP[configured_port], configured_port, calibration)
        self.ids = (*self.config.joint_ids, self.config.gripper_config[0])
        self.port = PortHandler(device)
        self.reader = GroupSyncRead(self.port, PacketHandler(2.0), 132, 4)
        for motor_id in self.ids:
            self.reader.addParam(motor_id)

    def __enter__(self):
        try:
            if not self.port.setBaudRate(1_000_000):
                raise RuntimeError(f"Could not open GELLO at {self.port.port_name}")
            self.port.ser.exclusive = True
        except Exception:
            self.__exit__(None, None, None)
            raise
        return self

    def __exit__(self, *_):
        if self.port.ser is not None:
            self.port.closePort()

    def read(self) -> np.ndarray:
        result = self.reader.txRxPacket()
        if result != COMM_SUCCESS:
            raise RuntimeError(f"GELLO encoder read failed: {self.reader.ph.getTxRxResult(result)}")
        counts = []
        for motor_id in self.ids:
            if not self.reader.isAvailable(motor_id, 132, 4):
                raise RuntimeError(f"No position feedback from GELLO motor {motor_id}")
            value = self.reader.getData(motor_id, 132, 4)
            counts.append(value - 2**32 if value >= 2**31 else value)
        raw = np.asarray(counts) * (np.pi / 2048)
        joints = (raw[:6] - self.config.joint_offsets) * self.config.joint_signs
        _, opened, closed = self.config.gripper_config
        closure = np.clip((np.rad2deg(raw[-1]) - opened) / (closed - opened), 0, 1)
        return np.append(joints, closure)


class CalibratedJoints:
    """Keep the calibrated absolute pose while handling whole encoder turns."""

    def __init__(self, reference: np.ndarray, limits: np.ndarray, target_offsets: np.ndarray,
                 leader_indices: np.ndarray, target_signs: np.ndarray):
        self.reference = reference
        self.limits = limits
        self.leader_indices = leader_indices
        self.target_signs = target_signs
        self.target_reference = reference + target_offsets
        self.unwrapped = reference.copy()

    def reset(self, leader: np.ndarray) -> np.ndarray:
        self.unwrapped = self.reference.copy()
        return self.update(leader)

    def update(self, leader: np.ndarray) -> np.ndarray:
        self.unwrap(leader)
        # Route motion from the reference pose so each UR5e joint keeps its own zero.
        leader_motion = self.unwrapped - self.reference
        target = self.target_reference + self.target_signs * leader_motion[self.leader_indices]
        # Keep tracking outside limits so reversing motion restores the same angle.
        return np.clip(target, self.limits[:, 0], self.limits[:, 1])

    def unwrap(self, leader: np.ndarray) -> np.ndarray:
        joints = leader[:6]
        turns = np.rint((self.unwrapped - joints) / (2 * np.pi))
        self.unwrapped = joints + (2 * np.pi) * turns
        return self.unwrapped
