"""MuJoCo simulation of BalanceBot: physics and sensors only, no controller.

    sim = Sim()                  # held upright by a "hand" until you release() it
    acc, gyro, pos, vel = sim.sense()
    sim.actuate(tau_left, tau_right)    # one control period (dt) of physics

The sensors are what the robot's sensors give: the IMU (accelerometer with gravity, gyro) in the
IMU's own axes, with noise and bias, and each wheel's angle and speed relative to the body
(rad, rad/s; + = rolling forward), quantised like the moteus encoder. A torque you send acts
from the next period, as on the robot. Torque is limited to 1.7 N m per wheel.
"""
import math, os
import numpy as np
import mujoco

ROOT = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(ROOT, "model", "balance_bot.xml")

# the simulated IMU's axes (they differ from the real pi3hat's: see robot.json)
SIM_IMU_UP = [1.0, 0.0, 0.0]
SIM_IMU_AXLE = [0.0, -1.0, 0.0]


class Sim:
    def __init__(self, dt=0.005, friction=0.6, battery_mass=1.0, torque_scale=1.0, imu_noise=1.0,
                 slippery_patch=0.0, lying=0, seed=0):
        """friction: wheel-floor. battery_mass, torque_scale: x the nominal (try a robot unlike the
        model). slippery_patch > 0: a 0.4 m strip with this friction 0.8 m ahead. lying: +1 / -1 to
        start lying on the front / back tennis ball instead of held upright."""
        spec = mujoco.MjSpec.from_file(MODEL)
        if slippery_patch > 0:
            g = spec.worldbody.add_geom()
            g.name = "patch"; g.type = mujoco.mjtGeom.mjGEOM_BOX
            g.size = [0.2, 1.0, 0.001]; g.pos = [1.0, 0, -0.0009]
            g.friction = [slippery_patch, 0.003, 0.0005]; g.priority = 1; g.rgba = [0.55, 0.75, 0.95, 1]
        self.m = m = spec.compile()
        b = m.body("battery").id
        m0 = m.body_mass[b]; m.body_mass[b] = m0 * battery_mass; m.body_inertia[b] *= battery_mass
        for g in ("wheel_L", "wheel_R", "floor"):
            m.geom_friction[m.geom(g).id][0] = friction
        for j in ("wheel_L", "wheel_R"):
            m.dof_frictionloss[m.joint(j).dofadr[0]] = 0.01     # bearing friction, N m
        self.d = mujoco.MjData(m)
        self.dt = dt
        self.n_sub = max(1, int(round(dt / m.opt.timestep)))
        self.torque_scale, self.imu_noise, self.lying = torque_scale, imu_noise, lying
        self.rng = np.random.default_rng(seed)
        self.gb = self.rng.uniform(-0.005, 0.005, 3)            # gyro bias, rad/s
        self.ab = self.rng.uniform(-0.05, 0.05, 3)              # accelerometer bias, m/s^2
        self.ids = {n: m.sensor(n).adr[0] for n in ("imu_acc", "imu_gyro", "pos_L", "pos_R", "vel_L", "vel_R")}
        self.chassis = m.body("chassis").id
        self.reset()

    def reset(self):
        mujoco.mj_resetData(self.m, self.d)
        t0 = math.radians(60.0 * self.lying if self.lying else 1.5)
        self.d.qpos[3:7] = [math.cos(t0 / 2), 0, math.sin(t0 / 2), 0]
        self.d.qpos[2] = self.m.geom("wheel_L").size[0]           # wheels on the floor
        mujoco.mj_forward(self.m, self.d)
        self.hold_q = self.d.qpos[:7].copy()
        self.t = 0.0
        self.held = not self.lying
        self.queue = [(0.0, 0.0)]                                  # one period of delay
        self.push_F = 0.0; self.push_until = -1.0
        for _ in range(int((1.5 if self.lying else 0.1) / self.dt)):   # settle (onto the ball)
            self.actuate(0.0, 0.0)
        self.t = 0.0

    # --- what the robot senses -----------------------------------------------------------
    def sense(self):
        s = self.d.sensordata; i = self.ids; k = self.imu_noise
        acc = s[i["imu_acc"]:i["imu_acc"] + 3] + self.ab + self.rng.normal(0, 0.03 * k, 3)
        gyro = s[i["imu_gyro"]:i["imu_gyro"] + 3] + self.gb + self.rng.normal(0, 0.003 * k, 3)
        q = 2 * math.pi / 16384
        pos = [round(s[i["pos_L"]] / q) * q, round(s[i["pos_R"]] / q) * q]
        vel = [s[i["vel_L"]] + self.rng.normal(0, 0.02), s[i["vel_R"]] + self.rng.normal(0, 0.02)]
        return acc.copy(), gyro.copy(), pos, vel

    # --- what you do ---------------------------------------------------------------------
    def actuate(self, tau_left, tau_right):
        """Send wheel torques (N m, + rolls the wheel forward) and run one period of physics."""
        self.queue.append((tau_left, tau_right))
        tl, tr = self.queue.pop(0)
        L = 1.7
        self.d.ctrl[0] = max(-L, min(L, tl * self.torque_scale))
        self.d.ctrl[1] = max(-L, min(L, tr * self.torque_scale))
        push = self.push_F if self.t < self.push_until else 0.0
        R = self.d.xmat[self.chassis].reshape(3, 3)
        base = self.d.xfrc_applied[self.chassis].copy()           # e.g. a mouse drag in the viewer
        for _ in range(self.n_sub):
            f = R @ [push, 0, 0]
            arm = self.d.xpos[self.chassis] + R @ [0, 0, 0.15] - self.d.xipos[self.chassis]
            self.d.xfrc_applied[self.chassis, :3] = base[:3] + f
            self.d.xfrc_applied[self.chassis, 3:] = base[3:] + np.cross(arm, f)
            if self.held:
                self._hand()
            mujoco.mj_step(self.m, self.d)
        self.d.xfrc_applied[self.chassis] = base
        self.t += self.dt

    def release(self):
        """The hand lets go."""
        self.held = False

    def lift(self, height=0.05):
        """A hand holds the robot this far off the floor (wheels spin freely)."""
        self.hold_q = self.d.qpos[:7].copy(); self.hold_q[2] += height
        self.held = True

    def push(self, newtons, duration=0.1):
        """Shove it forward (backward if < 0) at the battery's height, from now."""
        self.push_F, self.push_until = newtons, self.t + duration

    # --- the truth, for checking your estimates (the robot has no such thing) --------------
    def true_pitch(self):
        """Body pitch, rad, + = leaning forward."""
        R = self.d.xmat[self.chassis].reshape(3, 3)
        y, z = R[:, 1], R[:, 2]
        h = np.cross(y, [0, 0, 1.0]); h /= np.linalg.norm(h)
        return math.atan2(z @ h, z[2])

    def true_position(self):
        """x, y of the axle (m) and heading (rad) in the world."""
        R = self.d.xmat[self.chassis].reshape(3, 3)
        return self.d.qpos[0], self.d.qpos[1], math.atan2(R[1, 0], R[0, 0])

    def _hand(self):
        d, c = self.d, self.chassis
        mg = sum(self.m.body_mass) * 9.81
        f = -4000 * (d.qpos[:3] - self.hold_q[:3]) - 80 * d.qvel[:3] + [0, 0, mg]
        e = np.zeros(3)
        mujoco.mju_subQuat(e, d.qpos[3:7], self.hold_q[3:7])
        R = d.xmat[c].reshape(3, 3)
        tq = R @ (-60 * e - 3 * d.qvel[3:6])
        r = d.xpos[c] - d.xipos[c]
        d.xfrc_applied[c, :3] += f
        d.xfrc_applied[c, 3:] += tq + np.cross(r, f)
