"""A small GLFW viewer with a main-thread lifetime and MuJoCo mouse controls."""

from contextlib import contextmanager

import glfw
import mujoco


OVERVIEW_WIDTH = 0.55
PANEL_GAP = 4


def view_options():
    options = mujoco.MjvOption()
    options.geomgroup[3] = 0
    options.sitegroup[5] = 0
    return options


def overview_camera(model, data):
    camera = mujoco.MjvCamera()
    target_z = data.body("target").xpos[2]
    camera.lookat[:] = [0.36, 0.12, (0.10 + target_z) / 2]
    camera.distance = 1.8
    camera.azimuth = model.vis.global_.azimuth
    camera.elevation = model.vis.global_.elevation
    return camera


@contextmanager
def display():
    if not glfw.init():
        raise RuntimeError("Could not initialize GLFW for the X11 display")
    try:
        yield
    finally:
        glfw.terminate()


class Viewer:
    def __init__(self, model, data, on_key, *, title="GELLO | MuJoCo Jenga", size=(1050, 740)):
        self.model = model
        self.data = data
        self.on_key = on_key
        self.title = title
        self.size = size
        self.camera = overview_camera(model, data)
        self.options = view_options()
        self.wrist_camera = mujoco.MjvCamera()
        self.wrist_camera.type = mujoco.mjtCamera.mjCAMERA_FIXED
        self.wrist_camera.fixedcamid = model.camera("arm_grip_wrist").id
        self.status = "Starting…"
        self.scene = mujoco.MjvScene(model, maxgeom=1000)
        self.wrist_scene = mujoco.MjvScene(model, maxgeom=1000)
        # The Docker viewer uses software OpenGL. Avoid extra render passes for each viewport.
        for scene in (self.scene, self.wrist_scene):
            scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
            scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = 0
        self.previous_cursor = None

    def __enter__(self):
        self.window = glfw.create_window(*self.size, self.title, None, None)
        if not self.window:
            raise RuntimeError("Could not open the MuJoCo window")
        try:
            glfw.make_context_current(self.window)
            glfw.swap_interval(0)
            self.context = mujoco.MjrContext(self.model, mujoco.mjtFontScale.mjFONTSCALE_100)
            glfw.set_key_callback(self.window, self.key_pressed)
            glfw.set_cursor_pos_callback(self.window, self.mouse_move)
            glfw.set_scroll_callback(self.window, self.scroll)
        except Exception:
            glfw.destroy_window(self.window)
            raise
        return self

    def __exit__(self, *_):
        glfw.make_context_current(self.window)
        self.context.free()
        glfw.destroy_window(self.window)

    def key_pressed(self, window, key, _scancode, action, _mods):
        if action == glfw.PRESS:
            if key == glfw.KEY_ESCAPE:
                glfw.set_window_should_close(window, True)
            else:
                self.on_key(key)

    def mouse_move(self, window, x, y):
        previous = self.previous_cursor
        self.previous_cursor = (x, y)
        width, height = glfw.get_window_size(window)
        if previous is None or not (0 <= x < width * OVERVIEW_WIDTH and
                                    0 <= previous[0] < width * OVERVIEW_WIDTH):
            return
        if glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT) == glfw.PRESS:
            mode = mujoco.mjtMouse.mjMOUSE_ROTATE_V
        elif glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_RIGHT) == glfw.PRESS:
            mode = mujoco.mjtMouse.mjMOUSE_MOVE_V
        else:
            return
        mujoco.mjv_moveCamera(self.model, mode, (x - previous[0]) / max(1, height),
                              (y - previous[1]) / max(1, height), self.scene, self.camera)

    def scroll(self, window, _x, y):
        cursor_x, _ = glfw.get_cursor_pos(window)
        width, _ = glfw.get_window_size(window)
        if 0 <= cursor_x < width * OVERVIEW_WIDTH:
            mujoco.mjv_moveCamera(self.model, mujoco.mjtMouse.mjMOUSE_ZOOM, 0,
                                  -0.055 * y, self.scene, self.camera)

    def is_running(self):
        glfw.poll_events()
        return not glfw.window_should_close(self.window)

    def draw(self, state_lock, *, help_text):
        width, height = glfw.get_framebuffer_size(self.window)
        if width < 1 or height < 1:
            return

        overview_width = int(width * OVERVIEW_WIDTH)
        # Each camera clears its own viewport. Only the separator needs a fill.
        mujoco.mjr_rectangle(mujoco.MjrRect(overview_width, 0, PANEL_GAP, height), .08, .10, .13, 1)
        overview = mujoco.MjrRect(0, 0, overview_width, height)
        # Keep both views on the same physics tick. Never hold the lock while
        # rasterizing a viewport or swapping the window's back buffer.
        with state_lock:
            status = self.status
            for camera, scene in ((self.camera, self.scene), (self.wrist_camera, self.wrist_scene)):
                mujoco.mjv_updateScene(self.model, self.data, self.options, None, camera,
                                       mujoco.mjtCatBit.mjCAT_ALL, scene)
        mujoco.mjr_render(overview, self.scene, self.context)
        mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                           overview, "Overview\n" + status, help_text, self.context)
        right_x = overview_width + PANEL_GAP
        if right_x < width:
            wrist = mujoco.MjrRect(right_x, 0, width - right_x, height)
            mujoco.mjr_render(wrist, self.wrist_scene, self.context)
            mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                               wrist, "Wrist", "", self.context)
        glfw.swap_buffers(self.window)
