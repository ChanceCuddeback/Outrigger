"""A person who walks in a plane, for MuJoCo, with an exoskeleton on each ankle.

The body is seven stiff parts with the sizes and weights of Winter's tables. Each exoskeleton has a frame that turns about the ankle. A
motor drives it against the foot, and a cuff connects it to the shank, with some slack and some give.

x points forward and z up. Toes up, hip and knee bent and trunk forward are positive. Angles are in rad.
"""

import dataclasses

import mujoco
import numpy as np
from outrigger_python import device

GRAVITY = 9.81
SIDES = "rl"
CELLS = 8


@dataclasses.dataclass
class Body:
    mass: float = 78.0  # kg
    height: float = 1.75  # m
    roll: float = 0.0  # how much further to the toes than others this person rolls, as a share of the way from heel to ball
    # N·m that the shin muscle of the right leg can lift the toes with, at most. With drop foot, it is close to 0.
    shin: float = np.inf

    @property
    def thigh(self):
        return 0.245 * self.height

    @property
    def shank(self):
        return 0.246 * self.height

    @property
    def ankle(self):
        """The height of the ankle above the sole, with a shoe."""
        return 0.039 * self.height + 0.015

    @property
    def heel(self):
        """How far the heel is in front of the ankle, so negative."""
        return -0.034 * self.height

    @property
    def ball(self):
        return 0.077 * self.height


@dataclasses.dataclass
class Exo:
    """For one side. The weights, the slack and the give are guesses."""

    motor: float = 0.75  # kg, near the ankle
    cuff: float = 0.25  # kg, 0.3 m above it
    plate: float = 0.5  # kg, under the foot
    drag: float = 0.75  # N·m of friction in motor and gears without a load. From the datasheet of the CubeMars AK80-8
    rotor: float = 0.0079  # kg·m², as felt at the ankle. The same datasheet, see `MOTOR` in `crates/ankle`
    strength: float = 1.0  # how much torque the motor makes for the same current, compared to its datasheet
    air: float = 25.0  # °C
    hot: tuple | None = None  # °C of winding and housing when the walk begins. As warm as the air if nothing else is said
    strongest: float = 25.0  # N·m
    slack: float = np.radians(1.5)  # rad that the frame turns to each side before the cuff touches
    stiffness: float = 300.0  # N·m/rad of cuff and leg
    damping: float = 3.0  # N·m·s/rad
    delay: float = 0.004  # s from a reading until the motor pushes


# Where everything sits on the device, see `crates/ankle`. Here in m from the middle of the ankle: forward, outward and up.
DEVICE = device()


def from_ankle(name):
    forward, outward, up = DEVICE[name]
    return forward, outward + DEVICE["outside"], up


# One IMU is on the footplate, and one high on the bar to the cuff. Both have the axes of the device: x forward, y left, z up.
PLATE_IMU, BAR_IMU = from_ankle("plate_imu"), from_ankle("bar_imu")


def model(body, exo, terrain):
    """`terrain` is a list of geoms in MuJoCo's XML."""
    m, h = body.mass, body.height
    sole = np.linspace(body.heel, body.ball, 6)

    def leg(side):
        y = {"r": -0.09, "l": 0.09}[side]
        color = {"r": "0.85 0.6 0.45 1", "l": "0.6 0.42 0.32 1"}[side]
        blue = {"r": "0.12 0.44 0.7 1", "l": "0.1 0.33 0.52 1"}[side]
        balls = "".join(
            f'<geom name="sole_{side}{i}" type="sphere" size="0.012" pos="{x:.4f} 0 {0.012 - body.ankle:.4f}" mass="0" class="sole"/>'
            for i, x in enumerate(sole)
        )
        return f"""
        <body name="thigh_{side}" pos="0 {y} 0">
          <joint name="hip_{side}" axis="0 -1 0" armature="0.01"/>
          <inertial pos="0 0 {-0.433 * body.thigh}" mass="{0.1 * m}" diaginertia="{0.1 * m * (0.323 * body.thigh) ** 2} {0.1 * m * (0.323 * body.thigh) ** 2} 0.03"/>
          <geom type="capsule" size="0.06" fromto="0 0 -0.03 0 0 {-body.thigh + 0.04}" class="look" rgba="{color}"/>
          <body name="shank_{side}" pos="0 0 {-body.thigh}">
            <joint name="knee_{side}" axis="0 1 0" armature="0.01" limited="true" range="0.02 2.6" solreflimit="0.01 1"/>
            <inertial pos="0 0 {-0.433 * body.shank}" mass="{0.0465 * m}" diaginertia="{0.0465 * m * (0.302 * body.shank) ** 2} {0.0465 * m * (0.302 * body.shank) ** 2} 0.01"/>
            <geom type="capsule" size="0.042" fromto="0 0 0 0 0 {-body.shank + 0.03}" class="look" rgba="{color}"/>
            <body name="foot_{side}" pos="0 0 {-body.shank}">
              <joint name="ankle_{side}" axis="0 -1 0" armature="0.005" damping="0.5"/>
              <inertial pos="{0.03 * h} 0 {-0.5 * body.ankle}" mass="{0.0145 * m + exo.plate}" diaginertia="0.003 0.006 0.006"/>
              <geom type="box" size="{(body.ball - body.heel) / 2 + 0.02} 0.035 0.02" pos="{(body.ball + body.heel) / 2} 0 {0.026 - body.ankle}" class="look" rgba="0.25 0.27 0.3 1"/>
              {balls}
              <site name="foot_{side}" pos="{PLATE_IMU[0]} {np.sign(y) * PLATE_IMU[1]} {PLATE_IMU[2]}"/>
              <body name="frame_{side}">
                <site name="shank_{side}" pos="{BAR_IMU[0]} {np.sign(y) * BAR_IMU[1]} {BAR_IMU[2]}"/>
                <joint name="motor_{side}" axis="0 -1 0" armature="{exo.rotor}" frictionloss="{exo.drag}"/>
                <inertial pos="-0.01 0 {(exo.cuff * 0.3 + exo.motor * 0.04) / (exo.cuff + exo.motor)}" mass="{exo.cuff + exo.motor}" diaginertia="0.012 0.012 0.002"/>
                <geom type="cylinder" size="0.049 0.022" euler="1.5708 0 0" pos="0 {np.sign(y) * DEVICE["outside"]} 0" class="look" rgba="{blue}"/>
                <geom type="capsule" size="0.012" fromto="0 {np.sign(y) * 0.05} 0 0 {np.sign(y) * 0.05} 0.3" class="look" rgba="{blue}"/>
                <geom type="box" size="0.055 0.05 0.03" pos="0 0 0.3" class="look" rgba="{blue}"/>
              </body>
            </body>
          </body>
        </body>"""

    trunk = 0.678 * m
    sensors = "".join(f'<gyro name="{part}_gyro_{s}" site="{part}_{s}"/><accelerometer name="{part}_accel_{s}" site="{part}_{s}"/>' for s in SIDES for part in ("foot", "shank"))
    xml = f"""
    <mujoco>
      <compiler angle="radian"/>
      <option timestep="0.002" integrator="implicitfast" gravity="0 0 {-GRAVITY}"/>
      <visual><global offwidth="1280" offheight="720"/><headlight ambient="0.35 0.35 0.35" diffuse="0.45 0.45 0.45" specular="0 0 0"/><map znear="0.02"/></visual>
      <asset>
        <texture name="sky" type="skybox" builtin="gradient" rgb1="0.93 0.94 0.95" rgb2="0.78 0.82 0.86" width="64" height="64"/>
        <texture name="tiles" type="2d" builtin="checker" rgb1="0.72 0.75 0.78" rgb2="0.66 0.69 0.72" width="64" height="64"/>
        <material name="floor" texture="tiles" texrepeat="2 2" texuniform="true"/>
      </asset>
      <default>
        <default class="look"><geom contype="0" conaffinity="0" mass="0"/></default>
        <default class="sole"><geom contype="1" conaffinity="2" condim="3" friction="0.9 0.005 0.0001" solref="0.008 1" solimp="0.95 0.99 0.002" rgba="0.2 0.2 0.2 1"/></default>
        <default class="terrain"><geom contype="2" conaffinity="1" friction="0.9 0.005 0.0001" solref="0.008 1" solimp="0.95 0.99 0.002" material="floor"/></default>
      </default>
      <worldbody>
        <light pos="0 -3 5" dir="0 0.5 -1" directional="true" castshadow="false" diffuse="0.35 0.35 0.35"/>
        {"".join(terrain)}
        <body name="trunk" pos="0 0 {body.thigh + body.shank + body.ankle}">
          <joint name="x" type="slide" axis="1 0 0"/><joint name="z" type="slide" axis="0 0 1"/><joint name="lean" axis="0 1 0"/>
          <inertial pos="0 0 {0.626 * 0.47 * h - 0.05}" mass="{trunk}" diaginertia="{trunk * (0.496 * 0.47 * h) ** 2 * 0.6} {trunk * (0.496 * 0.47 * h) ** 2 * 0.6} 0.4"/>
          <geom type="capsule" size="0.11" fromto="0 0 0.05 0 0 {0.24 * h}" class="look" rgba="0.35 0.45 0.55 1"/>
          <geom type="sphere" size="0.1" pos="0 0 {0.4 * h}" class="look" rgba="0.85 0.6 0.45 1"/>
          {leg("r")}{leg("l")}
        </body>
      </worldbody>
      <sensor>{sensors}</sensor>
    </mujoco>"""
    return mujoco.MjModel.from_xml_string(xml)


def beyond(angle, slack):
    """How far an angle is beyond the slack."""
    return np.sign(angle) * max(abs(angle) - slack, 0.0)
