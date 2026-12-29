# outrigger

Control of exoskeletons, for chips and computers. It has no `std`, no heap and no `unsafe`.

> **Status:** just started, and not safe to wear.

- `ankle` finds out how the IMUs on foot and shank sit, and works out the angle of the ankle.
- `steps` finds heel strike, flat foot, heel off and swing from how fast both turn.
- `assist` turns that into a torque that helps to push off.
- `shaping` is another way to decide on that torque: it makes the leg feel lighter and springier, after the work of Robert Gregg's lab.
- `insole` turns the readings of force sensors under the foot into a force and its center, and adds them to `shaping`. It is optional.
- `limits` keeps the motor within its torque, its rate and its heat.

For two legs, take one `Assist` for each. They need to know nothing about each other.

All of them only see the past, take one reading at a time, and are a `Controller` of [Skeg](https://github.com/ChanceCuddeback/Skeg).
