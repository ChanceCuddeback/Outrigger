//! Prints the torque for each reading of the simulated walk, so that `python/test_module.py` can compare.

use std::error::Error;

use outrigger::{
    ankle::FindHinge,
    assist::{Assist, Profile},
    limits::Limits,
};
use recordings::trial::Trial;
use trimline::skeg::{Controller, Elapsed};

fn main() -> Result<(), Box<dyn Error>> {
    let trial = Trial::read("tests/data/simulated.csv".as_ref())?;
    let imus: Vec<_> = trial
        .moments
        .iter()
        .map(|moment| [moment.foot, moment.shank])
        .collect();
    let mut find = FindHinge::new();
    for imus in &imus {
        find.add(imus);
    }
    let law = Profile {
        torque: 15.0,
        start: 0.5,
        peak: 0.85,
        end: 0.95,
    };
    let limits = Limits {
        strongest: 25.0,
        average: 10.0,
        seconds: 20.0,
        rate: 500.0,
    };
    let mut assist = Assist::new(find.hinge().ok_or("no hinge")?, law, limits);
    for imus in &imus {
        let command = assist
            .step(imus, Elapsed::seconds(0.008))
            .ok_or("no time")?;
        // Python has more digits, so print all of them.
        println!("{}", f64::from(command.torque));
    }
    Ok(())
}
