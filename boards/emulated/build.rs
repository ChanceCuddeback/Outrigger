//! Tells the linker about the memory of the chip, and writes down what the sensors of a leg read that walks. The chip has no room to work that out.

use std::{env, error::Error, fs, path::Path};

use recordings::{made_up::Dice, worn::Worn};

/// Readings in a stride of 1.1 s, and pictures. That is one every 2 ms and one every 22 ms. The real lidar makes only two thirds of that.
const READINGS: u32 = 550;
const PICTURES: u32 = 50;

fn main() -> Result<(), Box<dyn Error>> {
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=build.rs");
    if env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("none") {
        return Ok(());
    }
    println!("cargo:rustc-link-search={}", env!("CARGO_MANIFEST_DIR"));
    println!("cargo:rustc-link-arg-bins=-Tlink.x");

    let to = env::var("OUT_DIR")?;
    let to = Path::new(&to);
    let (walks, mut dice) = (Worn { stands: 0.0 }, Dice(4));
    // The leg stands like at the first moment.
    let stands = Worn { stands: 1.0 };

    let mut motion = vec![];
    let moments = (0..READINGS).map(|i| (walks, f64::from(i) * 0.002));
    for (leg, time) in std::iter::once((stands, 0.0)).chain(moments) {
        let (imus, encoder) = leg.motion(time, &mut dice);
        // It moves in a plane, so the rest is 0.
        for imu in imus {
            motion.extend([imu.gyro.y, imu.accel.x, imu.accel.z]);
        }
        motion.push(encoder);
    }
    write(&to.join("motion.bin"), &motion)?;

    // Always the same number of points, so that each picture has its place.
    let mut pictures = vec![];
    for i in 0..PICTURES {
        let mut points = walks.picture(f64::from(i) * 0.022, &mut dice);
        points.resize(312, [f32::NAN; 2]);
        pictures.extend(points.into_iter().flatten());
    }
    write(&to.join("pictures.bin"), &pictures)?;
    Ok(())
}

fn write(to: &Path, numbers: &[f32]) -> Result<(), Box<dyn Error>> {
    let bytes: Vec<u8> = numbers.iter().flat_map(|x| x.to_le_bytes()).collect();
    Ok(fs::write(to, bytes)?)
}
