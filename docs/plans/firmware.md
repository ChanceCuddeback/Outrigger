# Plan: the firmware

**Why.** The controller only ran in simulators. On a chip, readings are late, buses hang, and two legs have to agree. Most of that can be tested without hardware.

**Decisions**

- **One chip for each leg,** with a link in between. Each works alone as far as it is safe: without the other one, it lets go.
- **All logic is in one rider,** the `Brain`. It has no clock and no hardware, so tests can give it anything. Drivers only deliver numbers.
- **Two ways to end.** Doubt lets go and comes back, as the controller always did. Faults stop for good, on both legs.
- **It begins only after a check,** because a wrong zero of the encoder looks fine until somebody walks.
- **A package of its own for each board,** in `boards`, as in Surf.

**Done:** `crates/firmware`, two legs in simulated time, and one leg on an emulated chip.

**Next**

1. Choose the board and the IMUs. It takes about 40 to 75 MHz of a Cortex-M4F for the controller alone, see [`boards/emulated`](../../boards/emulated/README.md#what-it-costs).
2. Drivers for them, and for the `ODrive` over CAN. Turn on the watchdog of the `ODrive` as well, so that it lets go if the chip dies.
3. A test of the motor before it begins, on a bench: a small torque, and the encoder has to turn the right way.
4. Record all readings on the device. For an exact replay, the controller has to be able to write down what it remembers.
