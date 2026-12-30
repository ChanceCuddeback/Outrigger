"""Films the simulated person on slopes, stairs and logs, with the reactive controller.

    MUJOCO_GL=egl python -m course.film walk.mp4
    MUJOCO_GL=egl python -m course.film walk.mp4 --imus-only

The red curve is the calf. Below, blue is what the motor does, and the dark line is what it would do if it knew the true torque of the ankle.
Needs FFmpeg, Pillow and Matplotlib. `--still` saves one picture of each scene instead.
"""

import argparse
import os
import subprocess
from multiprocessing import Pool

import mujoco
import numpy as np
from matplotlib import font_manager
from PIL import Image, ImageDraw, ImageFont

from course.exos import SHARE, reactive, rolling_for
from course.learn import FILE
from course.people import fit, run
from course.walk import column

WIDTH, HEIGHT, FPS = 1280, 720, 30
PICTURE = 440  # px of the height for the person, and the rest for the curves
WINDOW = 4.0  # s that the curves show
PAPER, INK, FAINT, CALF, MOTOR = "#f7f7f5", "#22262b", "#c9ccd0", "#c2413b", "#1f6fb2"
BREAKS = 7.0  # s
# Title, course, from and to in s, and whether the insole breaks
SCENES = [
    ("Uphill, 6°", "uphill", 4.0, 9.0, False),
    ("Stairs up", "stairs up", 4.0, 9.5, False),
    ("Stairs down", "stairs down", 4.0, 9.0, False),
    ("Over logs", "logs", 4.2, 13.2, False),
    ("Insole unplugged", "level", 4.5, 9.5, True),
]


def font(size, bold=False):
    path = font_manager.findfont(font_manager.FontProperties(family="DejaVu Sans", weight="bold" if bold else "normal"))
    return ImageFont.truetype(path, size)


class Take:
    """One walk, and all that is needed to draw it."""

    def __init__(self, title, course, breaks, imus_only, sees):
        self.title, self.breaks = title if not (breaks and imus_only) else "IMU unplugged", breaks
        walk = run(course, 0)

        def harm(side, time, foot, shank, cells, encoder):
            broken = [float("nan")] * 8 if side == "r" and time > BREAKS else None
            return (foot, shank, broken or cells, encoder) if not imus_only else (broken[:6] if broken else foot, shank, cells, encoder)

        harm = harm if breaks else None
        if imus_only:
            walk.controllers, _ = rolling_for(walk, fit(0), harm=harm, sees=sees)
        else:
            walk.controllers, _ = reactive(walk, fit(0), correction=np.loadtxt(FILE), harm=harm)
        log, fell = walk.go()
        assert fell is None
        self.poses, self.model, self.data = walk.poses, walk.model, walk.data
        self.time, self.calf, self.motor = column(log, "time"), column(log, "r_calf"), column(log, "r_motor")
        self.ideal = np.clip(SHARE * (self.calf + column(log, "r_cuff")), 0, 25)
        self.renderer = mujoco.Renderer(self.model, PICTURE, WIDTH)

    def picture(self, at):
        self.data.qpos[:] = self.poses[min(int(np.searchsorted(self.time, at)), len(self.poses) - 1)]
        mujoco.mj_forward(self.model, self.data)
        camera = mujoco.MjvCamera()
        camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        place = self.data.subtree_com[1]
        camera.lookat[:] = [place[0] + 0.25, 0, place[2] - 0.2]
        camera.distance, camera.azimuth, camera.elevation = 2.9, 78, -8
        self.renderer.update_scene(self.data, camera)
        return Image.fromarray(self.renderer.render())


def frame(take, at):
    image = Image.new("RGB", (WIDTH, HEIGHT), PAPER)
    draw = ImageDraw.Draw(image)
    image.paste(take.picture(at), (0, 0))
    draw.rounded_rectangle((16, 14, 40 + draw.textlength(take.title, font(28, True)), 60), 8, PAPER)
    draw.text((28, 37), take.title, INK, font(28, True), anchor="lm")
    left, right, shown = 330, WIDTH - 30, (take.time > at - WINDOW) & (take.time <= at)

    def curve(values, top, bottom, highest, color, width=0):
        def place(time, value):
            return left + (time - at + WINDOW) / WINDOW * (right - left), bottom - np.clip(value, 0, highest) / highest * (bottom - top)

        points = [place(t, v) for t, v in zip(take.time[shown][::3], values[shown][::3])]
        if len(points) < 3:
            return
        if width:
            draw.line(points, color, width, joint="curve")
        else:
            draw.polygon([(points[0][0], bottom), *points, (points[-1][0], bottom)], color)

    for top, bottom, highest in ((PICTURE + 16, PICTURE + 126, 180), (PICTURE + 150, HEIGHT - 20, 30)):
        for level in (0, highest // 2, highest):
            y = bottom - level / highest * (bottom - top)
            draw.line([(left, y), (right, y)], FAINT, 1)
            draw.text((left - 10, y), str(level), INK, font(15), anchor="rm")
    curve(take.calf, PICTURE + 16, PICTURE + 126, 180, CALF, 4)
    curve(take.motor, PICTURE + 150, HEIGHT - 20, 30, MOTOR)
    curve(take.ideal, PICTURE + 150, HEIGHT - 20, 30, INK, 2)
    draw.text((28, PICTURE + 60), "Calf", CALF, font(24, True), anchor="lm")
    draw.text((28, PICTURE + 88), "right leg, N·m", INK, font(17), anchor="lm")
    draw.text((28, PICTURE + 178), "Motor", MOTOR, font(24, True), anchor="lm")
    draw.text((28, PICTURE + 206), "line: 15 % of the truth", INK, font(17), anchor="lm")
    if take.breaks and at > BREAKS:
        text = "Unsure: motor lets go"
        wide = draw.textlength(text, font(24, True))
        draw.rounded_rectangle((WIDTH - wide - 44, 14, WIDTH - 16, 60), 8, CALF)
        draw.text((WIDTH - 30, 37), text, PAPER, font(24, True), anchor="rm")
    return image


def film(job):
    number, (title, course, start, stop, breaks), output, still, imus_only, sees = job
    take, name = Take(title, course, breaks, imus_only or sees, sees), f"{output}.{number}"
    if still:
        frame(take, stop - 0.6).save(f"{name}.png")
        return f"{name}.png"
    command = f"ffmpeg -y -loglevel error -f rawvideo -pix_fmt rgb24 -s {WIDTH}x{HEIGHT} -r {FPS} -i - -c:v libx264 -crf 20 -preset veryfast -pix_fmt yuv420p"
    with subprocess.Popen([*command.split(), f"{name}.part.mp4"], stdin=subprocess.PIPE) as ffmpeg:
        for k in range(round((stop - start) * FPS)):
            ffmpeg.stdin.write(frame(take, start + k / FPS).tobytes())
        ffmpeg.stdin.close()
    if ffmpeg.returncode:
        raise RuntimeError(f"FFmpeg failed for {title}")
    os.replace(f"{name}.part.mp4", f"{name}.mp4")
    return f"{name}.mp4"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("output")
    parser.add_argument("--still", action="store_true")
    parser.add_argument("--imus-only", action="store_true", help="with the controller that needs no insole")
    parser.add_argument("--distance", action="store_true", help="the same with distance sensors")
    args = parser.parse_args()
    with Pool(os.cpu_count()) as pool:
        parts = pool.map(film, [(i, scene, args.output, args.still, args.imus_only, args.distance) for i, scene in enumerate(SCENES)], chunksize=1)
    if args.still:
        return
    with open(f"{args.output}.txt", "w") as list_:
        list_.writelines(f"file '{os.path.abspath(part)}'\n" for part in parts)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", list_.name, "-c", "copy", "-movflags", "+faststart", args.output], check=True)
    for part in [*parts, list_.name]:
        os.remove(part)


if __name__ == "__main__":
    main()
