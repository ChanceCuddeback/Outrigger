"""Prints what the three checks find. Run it with `python -m checks 48` for 48 draws of each kind. That takes about 10 minutes on two cores."""

import sys

import numpy as np

from checks import control, observe, robust
from checks.draws import draw, share_of
from checks.run import many, seen


def main():
    count = int(sys.argv[1]) if len(sys.argv) > 1 else 48

    print("Observability: how much of a hidden value the board could tell, at best")
    for name, share, chance in seen(count):
        print(f"  {name:7s} {share:5.2f}   by chance alone up to {chance:.2f}")
    print("How hard the foot feels to turn, from a test torque, in kg·m²")
    for weak in (True, False):
        found = many("inertia", [(number, weak) for number in range(max(count // 2, 6))])
        values, sure, truth = (np.array([row[i] for row in found]) for i in range(3))
        good = np.isfinite(values)
        print(
            f"  {'weak' if weak else 'healthy'} shin: {np.median(values[good]):.3f}, for 9 of 10 between {np.percentile(values[good], 5):.3f} and {np.percentile(values[good], 95):.3f}. "
            f"The board thinks it is sure to ±{np.median(sure[good]):.3f}. The foot alone has {truth.mean():.3f}. No answer in {(~good).sum()} of {len(good)}"
        )

    time, torque, tight, slack = control.drawn(2000).T
    print("Controllability of a foot in the air, for 2000 draws")
    print(f"  toes from 27° down to 5° up: {1000 * np.median(time):.0f} ms at least, {1000 * np.percentile(time, 95):.0f} ms for 19 of 20, {1000 * time.max():.0f} ms for the worst")
    print(f"  within 150 ms that takes {np.median(torque):.1f} N·m (RMS), and {np.percentile(torque, 95):.1f} N·m for 19 of 20")
    print(f"  states that the motor reaches: {tight.min():.0f} of 4 with a tight cuff, {slack.max():.0f} of 4 within the slack")

    margins = 1000 * robust.drawn_margins(2000)
    print("Robustness")
    print(f"  the lift may be late by {np.median(margins):.0f} ms, by {np.percentile(margins, 5):.0f} ms for 19 of 20 draws, by {margins.min():.0f} ms for the worst")
    for weak in (False, True):
        found = many("judge", [draw(number, weak) for number in range(count)])
        falls = sum(row["fell"] is not None for row in found)
        up = [row for row in found if row["fell"] is None]
        shapes, trusts = (np.array([row[key] for row in up]) for key in ("shape", "trust"))
        print(
            f"  {'drop foot' if weak else 'healthy'}: {falls} of {count} fell, so at most {share_of(falls, count):.0%} would (95 % sure). "
            f"Shape {np.median(shapes):.2f}, least {shapes.min():.2f}. Trust {np.median(trusts):.2f}, least {trusts.min():.2f}"
        )


if __name__ == "__main__":
    main()
