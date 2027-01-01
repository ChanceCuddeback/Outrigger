"""Films two simulated walks next to each other: without help, and with a controller.

    MUJOCO_GL=egl MYOASSIST=../../myoassist python -m bench.film walk.mp4 --help-from shaping --amount 0.15 --walker used_shaping

Muscles get redder the harder they work. The curves show the right ankle: what the calf does, and what the motor adds. Needs FFmpeg,
Pillow and Matplotlib. `--still 7.5` saves a single picture instead.
"""

import argparse
import subprocess

import mujoco
import numpy as np
from matplotlib import font_manager
from PIL import Image, ImageDraw, ImageFont

from bench.exos import KG, fitting, put_on
from bench.record import WALKERS
from bench.walker import BEFORE, Device, Walker, column

WIDTH, HEIGHT, FPS = 1280, 720, 30
PICTURE = 470  # px of the height for the walkers, and the rest for the curves
WINDOW = 2.5  # s that the curves show
PAPER, INK, FAINT, CALF, MOTOR = "#f7f7f5", "#22262b", "#c9ccd0", "#c2413b", "#1f6fb2"


def font(size, bold=False):
    path = font_manager.findfont(font_manager.FontProperties(family="DejaVu Sans", weight="bold" if bold else "normal"))
    return ImageFont.truetype(path, size)


class Take:
    """One walk, and everything that is needed to draw it later."""

    def __init__(self, title, numbers, hinges, kind, amount, seconds):
        self.title = title
        # These walkers learned with a motor that had no rotor.
        walker = Walker(seconds, BEFORE, numbers=numbers)
        put_on(walker, hinges, kind, amount)
        self.model, data = walker.physics()
        self.poses, self.acts = [], []
        step = walker.controllers["r"]

        def watch(*readings):
            self.poses.append(data.qpos.copy())
            self.acts.append(data.act.copy())
            return step(*readings)

        walker.controllers["r"] = watch
        log, self.fell = walker.walk()
        self.time = column(log, "time")
        self.motor = column(log, "r_torque")
        # The log has the torque of the muscles one step late, and that does not show.
        self.calf = -column(log, "r_own")
        self.data = mujoco.MjData(self.model)
        self.model.vis.global_.offwidth, self.model.vis.global_.offheight = WIDTH, HEIGHT
        self.look()
        self.renderer = mujoco.Renderer(self.model, PICTURE, WIDTH // 2 - 4)

    def look(self):
        model = self.model
        light = model.vis.headlight
        light.ambient[:], light.diffuse[:], light.specular[:] = 0.45, 0.55, 0.1
        for i in range(model.ngeom):
            if model.body(model.geom_bodyid[i]).name.startswith("Tutorial"):
                model.geom_rgba[i] = [0.12, 0.44, 0.70, 1]
        # Which tendon belongs to which muscle.
        self.tendons = [
            (model.actuator_trnid[i, 0], model.actuator_actadr[i])
            for i in range(model.nu)
            if model.actuator_trntype[i] == mujoco.mjtTrn.mjTRN_TENDON and model.actuator_actadr[i] >= 0
        ]
        model.tendon_width[:] = np.maximum(model.tendon_width, 0.010)

    def picture(self, at):
        i = min(int(np.searchsorted(self.time, at)), len(self.time) - 1)
        self.data.qpos[:] = self.poses[i]
        mujoco.mj_forward(self.model, self.data)
        for tendon, muscle in self.tendons:
            on = float(np.clip(self.acts[i][muscle] * 1.6, 0, 1))
            self.model.tendon_rgba[tendon] = [0.45 + 0.5 * on, 0.45 - 0.33 * on, 0.55 - 0.45 * on, 0.35 + 0.65 * on]
        camera = mujoco.MjvCamera()
        camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        camera.lookat[:] = [self.data.body("pelvis").xpos[0] + 0.03, 0, 0.80]
        camera.distance, camera.azimuth, camera.elevation = 2.2, 90, -4
        self.renderer.update_scene(self.data, camera)
        return Image.fromarray(self.renderer.render())


def curves(draw, take, at, left, right, top, bottom, highest):
    def place(time, torque):
        return left + (time - at + WINDOW) / WINDOW * (right - left), bottom - max(torque, 0) / highest * (bottom - top)

    for level in range(0, int(highest) + 1, 50):
        y = place(at, level)[1]
        draw.line([(left, y), (right, y)], FAINT, 1)
        draw.text((left - 8, y), str(level), INK, font(16), anchor="rm")
    shown = (take.time > at - WINDOW) & (take.time <= at)
    if shown.sum() < 8:
        return
    time, calf, motor = (x[shown][::4] for x in (take.time, take.calf, take.motor))
    if motor.max() > 0.1 or take.motor.max() > 0.1:
        draw.polygon([place(time[0], 0), *map(place, time, motor), place(time[-1], 0)], MOTOR)
    draw.line(list(map(place, time, calf)), CALF, 4, joint="curve")


def frame(takes, at, speed):
    image = Image.new("RGB", (WIDTH, HEIGHT), PAPER)
    draw = ImageDraw.Draw(image)
    half = WIDTH // 2
    for i, take in enumerate(takes):
        x = i * (half + 4)
        image.paste(take.picture(at), (x, 0))
        draw.rounded_rectangle((x + 16, 14, x + 34 + draw.textlength(take.title, font(26, True)), 56), 8, PAPER)
        draw.text((x + 25, 35), take.title, INK, font(26, True), anchor="lm")
        curves(draw, take, at, x + 66, x + half - 24, PICTURE + 52, HEIGHT - 18, 150)
        draw.text((x + 66, PICTURE + 24), "Calf", CALF, font(20, True), anchor="lm")
        draw.text((x + 66 + 62, PICTURE + 24), "Motor", MOTOR, font(20, True), anchor="lm")
        draw.text((x + half - 24, PICTURE + 24), "right ankle, N·m", INK, font(18), anchor="rm")
    if speed != 1:
        text = f"{speed:g}× speed"
        wide = draw.textlength(text, font(22, True))
        draw.rounded_rectangle((WIDTH - wide - 40, 14, WIDTH - 14, 52), 8, INK)
        draw.text((WIDTH - 27, 33), text, PAPER, font(22, True), anchor="rm")
    return image


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("output")
    parser.add_argument("--help-from", default="shaping")
    parser.add_argument("--amount", type=float, default=0.15)
    parser.add_argument("--walker", default="used_shaping")
    parser.add_argument("--title", default="Energy shaping")
    parser.add_argument("--still", type=float)
    args = parser.parse_args()

    # From 6 s on, both walk steadily. First at normal speed, and then slowly.
    parts = [(6.0, 14.0, 1.0), (14.0, 16.5, 0.25)]
    hinges = fitting(np.loadtxt(WALKERS / "level.txt"), Device())
    end = parts[-1][1] + 0.5
    takes = [
        Take("Motors off", np.loadtxt(WALKERS / "used_off.txt"), hinges, "timed", 0, end),
        Take(args.title, np.loadtxt(WALKERS / f"{args.walker}.txt"), hinges, args.help_from, args.amount, end),
    ]
    if args.still:
        frame(takes, args.still, 0.25).save(args.output)
        return
    command = f"ffmpeg -y -loglevel error -f rawvideo -pix_fmt rgb24 -s {WIDTH}x{HEIGHT} -r {FPS} -i - -c:v libx264 -crf 20 -preset veryfast -pix_fmt yuv420p -movflags +faststart"
    with subprocess.Popen([*command.split(), args.output], stdin=subprocess.PIPE) as ffmpeg:
        for start, stop, speed in parts:
            for k in range(round((stop - start) / speed * FPS)):
                ffmpeg.stdin.write(frame(takes, start + k * speed / FPS, speed).tobytes())
        ffmpeg.stdin.close()
    if ffmpeg.returncode:
        parser.exit(1, "FFmpeg failed.\n")


if __name__ == "__main__":
    main()
