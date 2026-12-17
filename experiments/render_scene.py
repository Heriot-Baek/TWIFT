"""Render the actual MuJoCo task scenes at reset, without GELLO or a wearable."""

import argparse
from pathlib import Path
import sys

import mujoco
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from jenga import Jenga
from viewer import overview_camera, view_options


def render(task, output, width):
    sim = Jenga(task)
    model = sim.model
    height = round(width * 3 / 4)
    model.vis.global_.offwidth = width
    model.vis.global_.offheight = height
    options = view_options()
    views = (("overview", overview_camera(model, sim.data)), ("wrist", "arm_grip_wrist"))
    with mujoco.Renderer(model, height=height, width=width) as renderer:
        for name, camera in views:
            renderer.update_scene(sim.data, camera=camera, scene_option=options)
            image = Image.fromarray(renderer.render())
            path = output / f"{task}_{name}.png"
            image.save(path, dpi=(300, 300))
            print(path)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=("cups", "jenga", "both"), default="cups")
    parser.add_argument("--output", type=Path, default=HERE / "figures")
    parser.add_argument("--width", type=int, default=2000, help="Width of each 4:3 image in pixels")
    args = parser.parse_args()
    if args.width < 2:
        parser.error("--width must be at least 2 pixels")
    args.output.mkdir(parents=True, exist_ok=True)
    for task in ("cups", "jenga") if args.task == "both" else (args.task,):
        render(task, args.output, args.width)
