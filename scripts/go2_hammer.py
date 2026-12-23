"""Mouse-grabbable scanned hammer and breakable Unitree Go2 sandbox."""
import argparse
import json
from pathlib import Path
import time

import glfw
import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT / "mujoco-sampler" / "go2_hammer.xml"
REPORT = ROOT / "outputs" / "go2_hammer.json"
DAMAGE_FORCE_N = 80.0
STRIKE_SPEED_M_S = 4.5
FRAMES_PER_SECOND = 30


class ImpactSandbox:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(SCENE))
        self.data = mj.MjData(self.model)
        model = self.model
        self.base = model.body("base").id
        self.hammer = model.body("hammer").id
        hammer_joint = model.joint("hammer_free")
        self.hammer_qpos = int(hammer_joint.qposadr[0])
        self.hammer_qvel = int(hammer_joint.dofadr[0])
        motor_joints = model.actuator_trnid[:, 0]
        self.motor_qpos = model.jnt_qposadr[motor_joints]
        self.motor_qvel = model.jnt_dofadr[motor_joints]
        self.home = model.key("home").id
        self.stance = model.key_qpos[self.home, self.motor_qpos].copy()
        self.links = np.flatnonzero(model.body_rootid == self.base)
        self.fragments = np.array([
            model.body("fragment_" + model.body(int(link)).name).id
            for link in self.links
        ])
        self.fragment_joints = model.body_jntadr[self.fragments]
        self.fragment_qpos = model.jnt_qposadr[self.fragment_joints]
        self.fragment_qvel = model.jnt_dofadr[self.fragment_joints]
        self.geom_roots = model.body_rootid[model.geom_bodyid]
        self.robot_geoms = np.flatnonzero(self.geom_roots == self.base)
        self.fragment_geoms = np.flatnonzero(np.isin(self.geom_roots, self.fragments))
        self.original_groups = model.geom_group.copy()
        self.original_contype = model.geom_contype.copy()
        self.original_affinity = model.geom_conaffinity.copy()
        self.original_gravcomp = model.body_gravcomp.copy()
        self.contact_force = np.zeros(6)
        self.reset()

    def hide(self, geoms):
        self.model.geom_group[geoms] = 5
        self.model.geom_contype[geoms] = 0
        self.model.geom_conaffinity[geoms] = 0

    def reset(self):
        model = self.model
        model.geom_group[:] = self.original_groups
        model.geom_contype[:] = self.original_contype
        model.geom_conaffinity[:] = self.original_affinity
        model.body_gravcomp[:] = self.original_gravcomp
        self.hide(self.fragment_geoms)
        mj.mj_resetDataKeyframe(model, self.data, self.home)
        self.damaged = False
        self.first_hit_s = None
        self.damage_time_s = None
        self.peak_force_n = 0.0
        mj.mj_forward(model, self.data)

    def strike(self):
        """Lift the hammer behind the robot and propel it forward."""
        target = int(self.fragments[0]) if self.damaged else self.base
        start = self.data.xpos[target] + np.array([-0.50, 0.0, -0.035])
        start[2] = max(0.025, start[2])
        self.data.qpos[self.hammer_qpos:self.hammer_qpos + 7] = [
            *start, 1.0, 0.0, 0.0, 0.0
        ]
        self.data.qvel[self.hammer_qvel:self.hammer_qvel + 6] = [
            STRIKE_SPEED_M_S, 0.0, 0.0, 0.0, 0.0, 0.0
        ]
        mj.mj_forward(self.model, self.data)

    def break_apart(self):
        """Release each original link as a separate rigid body."""
        model, data = self.model, self.data
        mj.mj_forward(model, data)
        center = data.xpos[self.base].copy()
        for index, link in enumerate(self.links):
            link = int(link)
            pos = data.xpos[link].copy()
            quat = data.xquat[link].copy()
            velocity = np.zeros(6)
            mj.mj_objectVelocity(model, data, mj.mjtObj.mjOBJ_BODY, link, velocity, 0)

            # Give the disconnected links a small outward kick to show the break.
            offset = pos - center
            offset[2] = 0.0
            distance = np.linalg.norm(offset)
            direction = offset / max(distance, 0.01)
            pos += 0.05 * direction + np.array([0.0, 0.0, 0.035])
            outward_velocity = 1.7 * direction + np.array([0.0, 0.0, 0.75])
            rotation = data.xmat[link].reshape(3, 3)
            angular = rotation.T @ velocity[:3] + np.array([1.0, -1.0, 0.5])
            qpos = int(self.fragment_qpos[index])
            qvel = int(self.fragment_qvel[index])
            data.qpos[qpos:qpos + 7] = np.r_[pos, quat]
            data.qvel[qvel:qvel + 6] = np.r_[velocity[3:] + outward_velocity, angular]

        self.hide(self.robot_geoms)
        model.geom_group[self.fragment_geoms] = self.original_groups[self.fragment_geoms]
        model.geom_contype[self.fragment_geoms] = self.original_contype[self.fragment_geoms]
        model.geom_conaffinity[self.fragment_geoms] = self.original_affinity[self.fragment_geoms]
        model.body_gravcomp[self.fragments] = 0.0
        model.body_gravcomp[self.links] = 1.0

        # Park the now-invisible intact assembly safely outside the arena.
        free_joint = model.body_jntadr[self.base]
        qpos = int(model.jnt_qposadr[free_joint])
        data.qpos[qpos:qpos + 3] = [50.0, 0.0, 5.0]
        data.qvel[int(model.jnt_dofadr[free_joint]):int(model.jnt_dofadr[free_joint]) + 6] = 0.0
        data.qvel[self.motor_qvel] = 0.0
        data.ctrl[:] = 0.0
        self.damaged = True
        self.damage_time_s = float(data.time)
        mj.mj_forward(model, data)
        print(f"Robot broke into {len(self.fragments)} separate pieces!", flush=True)

    def step(self):
        if self.damaged:
            self.data.ctrl[:] = 0.0
        else:
            desired = self.stance - self.data.qpos[self.motor_qpos]
            torque = 65.0 * desired - 3.0 * self.data.qvel[self.motor_qvel]
            self.data.ctrl[:] = np.clip(
                torque, self.model.actuator_ctrlrange[:, 0],
                self.model.actuator_ctrlrange[:, 1]
            )
        mj.mj_step(self.model, self.data)
        force = 0.0
        for index in range(self.data.ncon):
            contact = self.data.contact[index]
            roots = {self.geom_roots[contact.geom1], self.geom_roots[contact.geom2]}
            if self.hammer in roots and (
                self.base in roots or any(fragment in roots for fragment in self.fragments)
            ):
                mj.mj_contactForce(self.model, self.data, index, self.contact_force)
                force = max(force, abs(float(self.contact_force[0])))
        if force > 0.0 and self.first_hit_s is None:
            self.first_hit_s = float(self.data.time)
        self.peak_force_n = max(self.peak_force_n, force)
        if not self.damaged and force >= DAMAGE_FORCE_N:
            self.break_apart()


class HammerGrab:
    def __init__(self, sandbox):
        self.sandbox = sandbox
        self.perturb = mj.MjvPerturb()
        self.active = False

    def begin(self, scene, options, aspect, x, y):
        model, data = self.sandbox.model, self.sandbox.data
        point = np.zeros(3)
        geom = np.zeros(1, dtype=np.int32)
        flex = np.zeros(1, dtype=np.int32)
        skin = np.zeros(1, dtype=np.int32)
        body = mj.mjv_select(model, data, options, aspect, x, y, scene, point, geom, flex, skin)
        if body != self.sandbox.hammer:
            return False
        self.perturb.select = body
        self.perturb.localpos[:] = data.xmat[body].reshape(3, 3).T @ (point - data.xpos[body])
        mj.mjv_initPerturb(model, data, scene, self.perturb)
        self.perturb.active = int(mj.mjtPertBit.mjPERT_TRANSLATE)
        self.active = True
        return True

    def move(self, scene, dx, dy, horizontal=False):
        action = mj.mjtMouse.mjMOUSE_MOVE_H if horizontal else mj.mjtMouse.mjMOUSE_MOVE_V
        mj.mjv_movePerturb(
            self.sandbox.model, self.sandbox.data, action, dx, dy, scene, self.perturb
        )

    def release(self):
        self.active = False
        self.perturb.active = 0
        self.perturb.select = 0
        self.sandbox.data.xfrc_applied[:] = 0.0

    def apply(self):
        self.sandbox.data.xfrc_applied[:] = 0.0
        if self.active:
            mj.mjv_applyPerturbForce(self.sandbox.model, self.sandbox.data, self.perturb)


def make_camera_scene(sandbox, grab):
    camera = mj.MjvCamera()
    mj.mjv_defaultFreeCamera(sandbox.model, camera)
    camera.lookat[:] = [-0.18, 0.0, 0.18]
    camera.distance = 1.55
    camera.azimuth = 90.0
    camera.elevation = -22.0
    options = mj.MjvOption()
    options.geomgroup[3] = 0
    options.geomgroup[5] = 0
    scene = mj.MjvScene(sandbox.model, maxgeom=2000)
    mj.mjv_updateScene(sandbox.model, sandbox.data, options, grab.perturb,
                      camera, mj.mjtCatBit.mjCAT_ALL, scene)
    scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = 0
    scene.flags[mj.mjtRndFlag.mjRND_REFLECTION] = 0
    return camera, options, scene


def check_grab(sandbox):
    """Exercise the actual ray picker, grip constraint, motion, and release."""
    grab = HammerGrab(sandbox)
    camera, options, scene = make_camera_scene(sandbox, grab)
    gl_camera = mj.mjv_averageCamera(scene.camera[0], scene.camera[1])
    target = sandbox.data.xpos[sandbox.hammer] + np.array([0.10, 0.0, 0.04])
    relative = target - gl_camera.pos
    right = np.cross(gl_camera.forward, gl_camera.up)
    depth = np.dot(relative, gl_camera.forward)
    aspect = 1.6
    frustum_height = gl_camera.frustum_top - gl_camera.frustum_bottom
    x = 0.5 + (np.dot(relative, right) * gl_camera.frustum_near / depth -
               gl_camera.frustum_center) / (frustum_height * aspect)
    y = (np.dot(relative, gl_camera.up) * gl_camera.frustum_near / depth -
         gl_camera.frustum_bottom) / frustum_height
    selected = False
    for dx, dy in ((0, 0), (.015, 0), (-.015, 0), (0, .015), (0, -.015)):
        if grab.begin(scene, options, aspect, x + dx, y + dy):
            selected = True
            break
    if not selected:
        raise RuntimeError("Hammer was not selected by the mouse ray")
    initial_z = float(sandbox.data.xpos[sandbox.hammer, 2])
    grab.move(scene, 0.0, -0.25)
    for _ in range(round(0.6 / sandbox.model.opt.timestep)):
        grab.apply()
        sandbox.step()
    mj.mj_forward(sandbox.model, sandbox.data)
    held_z = float(sandbox.data.xpos[sandbox.hammer, 2])
    grab.release()
    for _ in range(round(0.8 / sandbox.model.opt.timestep)):
        grab.apply()
        sandbox.step()
    mj.mj_forward(sandbox.model, sandbox.data)
    released_z = float(sandbox.data.xpos[sandbox.hammer, 2])
    return held_z - initial_z, held_z - released_z


def run_check():
    sandbox = ImpactSandbox()
    lift, drop = check_grab(sandbox)
    sandbox.reset()
    model, data = sandbox.model, sandbox.data
    for _ in range(round(0.7 / model.opt.timestep)):
        sandbox.step()
    settled_base_z = float(data.xpos[sandbox.base, 2])
    prestrike_contact = sandbox.first_hit_s is not None
    sandbox.strike()
    for _ in range(round(1.8 / model.opt.timestep)):
        sandbox.step()
    mj.mj_forward(model, data)
    pieces = data.xpos[sandbox.fragments]
    spread = float(np.max(np.linalg.norm(pieces[:, None, :2] - pieces[None, :, :2], axis=2)))
    independent = int(np.count_nonzero(model.jnt_type[sandbox.fragment_joints] == mj.mjtJoint.mjJNT_FREE))
    passed = (
        lift > 0.08 and drop > 0.08
        and not prestrike_contact and settled_base_z > 0.18
        and sandbox.first_hit_s is not None and sandbox.damaged
        and independent == 13 and spread > 0.60
        and np.isfinite(data.qpos).all() and not np.any(data.warning.number)
    )
    result = {
        "scene": SCENE.name,
        "mujoco": mj.__version__,
        "hammer_mass_kg": round(float(model.body_mass[sandbox.hammer]), 4),
        "mouse_pick_succeeded": True,
        "mouse_grab_lift_m": round(lift, 4),
        "mouse_release_drop_m": round(drop, 4),
        "prestrike_base_z_m": round(settled_base_z, 4),
        "contact_before_strike": prestrike_contact,
        "first_hammer_robot_contact_s": sandbox.first_hit_s,
        "peak_hammer_robot_normal_force_n": round(sandbox.peak_force_n, 3),
        "damage_threshold_n": DAMAGE_FORCE_N,
        "drive_disabled": sandbox.damaged,
        "damage_time_s": sandbox.damage_time_s,
        "independent_robot_pieces": independent if sandbox.damaged else 0,
        "fragment_spread_m": round(spread, 4) if sandbox.damaged else None,
        "passed": bool(passed),
    }
    sandbox.reset()
    restored = (
        not sandbox.damaged
        and np.all(model.geom_group[sandbox.fragment_geoms] == 5)
        and np.array_equal(model.geom_group[sandbox.robot_geoms], sandbox.original_groups[sandbox.robot_geoms])
        and data.xpos[sandbox.base, 2] > 0.18
    )
    result["reset_restored_robot"] = bool(restored)
    result["passed"] = bool(passed and restored)
    REPORT.parent.mkdir(exist_ok=True)
    REPORT.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2), flush=True)
    if not result["passed"]:
        raise SystemExit(1)


def play():
    sandbox = ImpactSandbox()
    model, data = sandbox.model, sandbox.data
    grab = HammerGrab(sandbox)
    camera, options, scene = make_camera_scene(sandbox, grab)
    if not glfw.init():
        raise RuntimeError("GLFW initialization failed")
    window = glfw.create_window(1100, 700, "Go2 Hammer | Grab and Break", None, None)
    if not window:
        glfw.terminate()
        raise RuntimeError("Could not create the viewer")
    glfw.make_context_current(window)
    glfw.swap_interval(1)
    context = mj.MjrContext(model, mj.mjtFontScale.mjFONTSCALE_100)
    last_cursor = glfw.get_cursor_pos(window)
    paused = False

    def on_key(win, key, scancode, action, mods):
        nonlocal paused
        if action != glfw.PRESS:
            return
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(win, True)
        elif key == glfw.KEY_ENTER:
            grab.release()
            sandbox.strike()
            paused = False
        elif key == glfw.KEY_BACKSPACE:
            grab.release()
            sandbox.reset()
            paused = False
        elif key == glfw.KEY_SPACE:
            paused = not paused

    def on_button(win, button, action, mods):
        nonlocal last_cursor, paused
        last_cursor = glfw.get_cursor_pos(win)
        if button != glfw.MOUSE_BUTTON_LEFT:
            return
        if action == glfw.RELEASE:
            grab.release()
        elif action == glfw.PRESS:
            width, height = glfw.get_window_size(win)
            if width > 0 and height > 0:
                grab.begin(scene, options, width / height,
                           last_cursor[0] / width, 1.0 - last_cursor[1] / height)
                if grab.active:
                    paused = False

    def on_move(win, x, y):
        nonlocal last_cursor
        _, height = glfw.get_window_size(win)
        dx, dy = (x - last_cursor[0]) / max(height, 1), (y - last_cursor[1]) / max(height, 1)
        last_cursor = (x, y)
        shift = (glfw.get_key(win, glfw.KEY_LEFT_SHIFT) == glfw.PRESS or
                 glfw.get_key(win, glfw.KEY_RIGHT_SHIFT) == glfw.PRESS)
        if grab.active:
            grab.move(scene, dx, dy, horizontal=shift)
        elif glfw.get_mouse_button(win, glfw.MOUSE_BUTTON_RIGHT) == glfw.PRESS:
            mj.mjv_moveCamera(model, mj.mjtMouse.mjMOUSE_ROTATE_V, dx, dy, camera)
        elif glfw.get_mouse_button(win, glfw.MOUSE_BUTTON_MIDDLE) == glfw.PRESS:
            mj.mjv_moveCamera(model, mj.mjtMouse.mjMOUSE_MOVE_V, dx, dy, camera)

    def on_scroll(win, x, y):
        mj.mjv_moveCamera(model, mj.mjtMouse.mjMOUSE_ZOOM, 0, -0.05 * y, camera)

    glfw.set_key_callback(window, on_key)
    glfw.set_mouse_button_callback(window, on_button)
    glfw.set_cursor_pos_callback(window, on_move)
    glfw.set_scroll_callback(window, on_scroll)
    steps = max(1, round(1 / (FRAMES_PER_SECOND * model.opt.timestep)))
    try:
        while not glfw.window_should_close(window):
            start = time.perf_counter()
            glfw.poll_events()
            if not paused:
                for _ in range(steps):
                    grab.apply()
                    sandbox.step()
            width, height = glfw.get_framebuffer_size(window)
            if width <= 0 or height <= 0:
                glfw.wait_events_timeout(0.05)
                continue
            viewport = mj.MjrRect(0, 0, width, height)
            mj.mjv_updateScene(model, data, options, grab.perturb, camera,
                              mj.mjtCatBit.mjCAT_ALL, scene)
            mj.mjr_render(viewport, scene, context)
            controls = "Left drag\nShift + left drag\nRight drag / wheel\nEnter\nBackspace / Space"
            actions = "Grab / swing hammer\nMove in depth\nOrbit / zoom\nAutomatic strike\nReset / pause"
            mj.mjr_overlay(mj.mjtFont.mjFONT_NORMAL, mj.mjtGridPos.mjGRID_TOPLEFT,
                           viewport, controls, actions, context)
            status = "BROKEN: 13 detached pieces" if sandbox.damaged else "Grab the hammer by its handle"
            if grab.active:
                status = "Holding hammer - release to throw"
            if paused:
                status = "PAUSED"
            mj.mjr_overlay(mj.mjtFont.mjFONT_NORMAL, mj.mjtGridPos.mjGRID_BOTTOMLEFT,
                           viewport, status, f"Peak impact: {sandbox.peak_force_n:.0f} N", context)
            glfw.swap_buffers(window)
            time.sleep(max(0, steps * model.opt.timestep - (time.perf_counter() - start)))
    finally:
        context.free()
        glfw.destroy_window(window)
        glfw.terminate()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    if args.check:
        run_check()
    else:
        play()
