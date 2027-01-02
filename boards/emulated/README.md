# Emulated chip

The [firmware](../../crates/firmware) of the right leg on a Cortex-M4F, without having one. [QEMU](https://www.qemu.org) emulates the chip. CI runs this for every change.

```sh
rustup target add thumbv7em-none-eabihf
# QEMU is in the package `qemu-system-arm` on Debian and Ubuntu, and `qemu` in Homebrew.
cargo run --release --target thumbv7em-none-eabihf
```

The leg walks by a formula (`recordings::worn`), and does not feel the motor. Somebody stands, presses the button, walks for 8 s, and then the bus of the IMUs hangs. The run
fails if the motor does not push, pushes while the leg swings, goes on without readings, or if a single reading was lost.

## What it costs

Counted in January 2027 with Rust 1.100, optimized for speed. CI prints the present figures.

| What | Instructions | How often |
| --- | --- | --- |
| A reading of IMUs and encoder | 70 000, and 85 000 at most | 500 per second |
| A picture of the lidar with 312 points | 75 000, and 78 000 at most | 30 per second |
| **Together** | **37 million per second** | |

The controller keeps 6.3 KB, and the waves 3.6 KB. A reading becomes torque within 1.5 ms here.

**A chip needs more cycles than instructions:** one to two for each, and more with slow flash. So this takes 40 to 75 MHz of a Cortex-M4F or M33, and one with 150 MHz or more has room
for drivers. This emulated one does 125 million instructions per second. With 31 million, it lost more than a quarter of its readings.

## What it does not show

- **Hardware.** There are no sensors, buses, DMA or motors in here.
- **Speed.** The emulator counts instructions, not clock cycles.
- **The other leg.** It is a formula as well. Two real devices talk to each other in the tests of the firmware.

`src/clock.rs` is from Surf. Use the one of your chip's Embassy crate instead.
