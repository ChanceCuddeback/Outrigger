//! An insole with cheap force sensors between the foot and the plate of the device, as in `python/course/insole.py`.
//!
//! It is the FSR-12 of FSRTEK, see [`outrigger_ankle::INSOLE`]. Guesses, because its maker says nothing about them: how wide flesh and shoe spread the
//! force, how the cells creep, their noise, and that each cell of a row gets another part of the force.

use outrigger_ankle::{CELLS, INSOLE, ROWS, rows};

use crate::sensors::{Random, SOLE};

/// A force at one point gets so wide on its way through flesh and shoe, in m, as a standard deviation.
const SPREAD: f64 = 0.02;
/// Each cell is off by up to this share, by its maker.
const ERROR: f64 = 0.1;
/// Cells under a lasting load read more and more, by up to this share, within so many s.
const CREEPS: f64 = 0.05;
const CREEP_TIME: f64 = 2.0;
/// Of each cell, in N.
const NOISE: f64 = 0.2;
/// Below this force on the whole foot, in N, it is in the air.
const AIR: f64 = 30.0;
/// The straps hold the foot if the motor turns the plate more than that. In m.
const FARTHEST: f64 = 0.05;

/// One insole.
#[derive(Clone, Debug)]
pub struct Sheet {
    /// Where the rows really are, in m in front of the ankle.
    rows: [f64; ROWS],
    /// Which share of the force over a row each cell reads.
    gains: [f64; CELLS],
    /// Those read nothing.
    dead: Vec<usize>,
    crept: [f64; CELLS],
    random: Random,
}

/// Where the rows are on the foot of the walker if it is the insole of the device, in m in front of the ankle.
#[must_use]
pub fn usual() -> [f64; ROWS] {
    rows(SOLE[0] as f32).map(f64::from)
}

/// The share of a normal distribution below `x` standard deviations, by Abramowitz and Stegun (7.1.25). Off by less than 0.00003.
fn below(x: f64) -> f64 {
    let t = 1.0 / (1.0 + 0.470_47 * x.abs() / std::f64::consts::SQRT_2);
    let tail =
        0.5 * t * (0.348_024_2 + t * (-0.095_879_8 + t * 0.747_855_6)) * (-0.5 * x * x).exp();
    if x < 0.0 { tail } else { 1.0 - tail }
}

impl Sheet {
    /// With its rows at these places, in m in front of the ankle. The same `seed` gives the same errors.
    #[must_use]
    pub fn new(seed: u64, rows: [f64; ROWS]) -> Self {
        let mut random = Random::new(seed ^ 0x50_1e);
        let [width, across] = [INSOLE.size[1], INSOLE.cell[1]].map(f64::from);
        let mut gains = [0.0; CELLS];
        for row in gains.chunks_mut(CELLS / ROWS) {
            // Each column gets another part of the load, and together they get all of it.
            let parts: [f64; 3] = std::array::from_fn(|_| 0.5 + random.uniform());
            let all: f64 = parts.iter().sum();
            for (gain, part) in row.iter_mut().zip(parts) {
                let off = 1.0 + ERROR * (2.0 * random.uniform() - 1.0);
                *gain = off * part / all * 3.0 * across / width;
            }
        }
        Self {
            rows,
            gains,
            dead: Vec::new(),
            crept: [0.0; CELLS],
            random,
        }
    }

    /// From now on, these cells read nothing. They count row by row from the heel on.
    pub fn kill(&mut self, cells: impl IntoIterator<Item = usize>) {
        self.dead.extend(cells);
    }

    /// What the cells read, in N. `pushes` are places in m in front of the ankle and forces in N between plate and floor. `motor` is what it does to the plate, in N·m, and
    /// positive pushes the toes down. So the foot pushes further back on the insole than the plate on the floor.
    pub fn read(&mut self, pushes: &[[f64; 2]], motor: f64, seconds: f64) -> [f64; CELLS] {
        let force: f64 = pushes.iter().map(|[_, push]| push).sum();
        let back = if force > AIR {
            (motor / force).clamp(-FARTHEST, FARTHEST)
        } else {
            0.0
        };
        let half = f64::from(INSOLE.cell[0]) / 2.0;
        let on = self.rows.map(|row| -> f64 {
            pushes
                .iter()
                .map(|[place, push]| {
                    let far = place - back - row;
                    push * (below((far + half) / SPREAD) - below((far - half) / SPREAD))
                })
                .sum()
        });
        let [least, most] = INSOLE.range.map(f64::from);
        std::array::from_fn(|i| {
            let felt = self.gains[i] * on[i / (CELLS / ROWS)];
            self.crept[i] += (felt - self.crept[i]) * seconds / CREEP_TIME;
            let read = felt + CREEPS * self.crept[i] + NOISE * self.random.normal();
            if read < least || self.dead.contains(&i) {
                0.0
            } else {
                read.min(most)
            }
        })
    }
}
