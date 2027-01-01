# outrigger

Control of exoskeletons, for chips and computers. It has no `std`, no heap and no `unsafe`.

> **Status:** just started, and not safe to wear.

- `ankle` finds out how the IMUs on foot and shank sit, and works out the angle of the ankle.
- `joint` works out that angle from the push that both sides of the joint feel, also while the leg moves. It checks the encoder.
- `tilt` works out how the foot is tilted from the floor that its ball stands on. It is an error-state Kalman filter.
- `steps` finds heel strike, flat foot, heel off and swing from how fast both turn.
- `assist` turns that into a torque that helps to push off.
- `shaping` is another way to decide on that torque: it makes the leg feel lighter and springier, after the work of Robert Gregg's lab.
- `insole` turns the readings of force sensors under the foot into a force and its center, and adds them to `shaping`. It is optional.
- `reactive` is a controller that only reacts to what the floor does now. It knows no steps, so it also works on stairs and over logs. It is made
  of three parts: `moment` works out what the ankle has to hold, `doubt` lets go when the sensors contradict each other, and `probe` checks
  the insole with small pushes of the motor. It needs an insole under the plate and the encoder of the motor.
- `rolling` is its smaller sister, and needs no force sensor: only the IMUs, the encoder of the motor, and a device on the other leg. `footing`
  finds out for it which part of the foot stands on the floor. A distance sensor beside the ball of the foot can help it, but is not needed.
- `feel` finds out how hard a foot is to turn, from a small test torque. Nothing uses it yet.
- **`seeing` is the whole controller, for both directions of the ankle.** It has a small lidar on the device, and no sensor below the foot.
  [`outrigger-ankle`](../ankle) has its settings for the ankle device. `floor` keeps a map of what the lidar has seen, and follows the foot over it.
- `smooth` is the law inside: one formula without any states. It takes the gap below the foot from `floor`, or from a distance sensor.
- `need` finds out whether the toes hang at all, and leaves a healthy shin alone.
- `clearance` lifts the toes higher for the next steps if they came too close to the floor, such as on stairs.
- `ahead` sees a step up with a small lidar on the device, and lifts the toes before it. Both legs should tell each other (`hear`), because the first stair may be in view of one
  of them only.
- `swing` holds the toes up in the air and lowers them softly after the heel has landed, for people with drop foot. `smooth` can use it.
- `prefer` looks for the best value of one setting while somebody walks, with nothing but the sensors of the device. It is off by default, and not worth
  it yet.
- `fit` measures how loose the cuff is, with a slow sweep of the motor.
- `bar` measures what the leg really gets, with a force and torque sensor between actuator and bar, and how far the leg moves in the cuff, with an IMU on its fabric. For a prototype:
  no controller needs it.
- `motor` is a model of a geared motor: current, torque, friction, the inertia of the rotor, and how warm winding and housing get. All simulators use it.
- `warmth` knows how warm winding and housing are, and makes the push smaller before they get too hot. `smooth` can use it.
- `limits` keeps the motor within its torque, its rate and its heat.

For two legs, take one `Assist` for each. They need to know nothing about each other. Two `Reactive` should tell each other how hard the
floor pushes, because both together have to carry the person.

All of them only see the past, take one reading at a time, and are a `Controller` of [Skeg](https://github.com/ChanceCuddeback/Skeg).
