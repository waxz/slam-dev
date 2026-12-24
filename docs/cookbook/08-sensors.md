# 8. Sensors, clocks and the shape of errors

*Level: beginner to intermediate. Needs: chapters 2 and 3.*

An estimator is a statement about sensors. Most "algorithm" failures are sensors that do not do what the program believes.

## Lidar

Measures range by the travel time of light, 1–3 cm noise, up to 50–200 m.

- **2-D:** one plane, e.g. 180 beams.
- **Spinning 3-D:** 16 to 128 rings, 10–20 turns per second, about 100 000 points per turn. Dense along a ring, sparse between rings.
- **Solid state (e.g. Livox):** a narrow view and a non-repeating pattern: there are no rings, so "previous ring" logic breaks.

Things to handle: returns from the robot itself (a minimum range), glass and mirrors, rain and dust, grazing angles (range noise grows), mixed pixels at edges (a point between two surfaces).

**A sweep is not a photo.** It takes 0.1 s. At 1.5 m/s the sensor moves 15 cm meanwhile; at 100 °/s it turns 10°, which is 1.7 m at 10 m range. Each point carries its own time, and must be moved to one common time: **deskewing** (chapter 11).

## Camera

Measures the *direction* of light, 30 times a second, with colour. Depth is not measured: one camera cannot tell a doll's house from a house (scale). Details in chapter 15.

- **Global shutter** exposes all rows together, **rolling shutter** row by row: the same skew problem as a lidar.
- Motion blur, automatic exposure, darkness, repeated texture.
- Two cameras (stereo) or a depth sensor give scale. Stereo depth error grows as $\sigma_z\approx\frac{z^2}{fb}\sigma_d$: quadratic in the distance.

## IMU

Three gyroscopes and three accelerometers at 100–1000 Hz.

$$\tilde\omega=\omega+b_g+n_g,\qquad \tilde a=R^\top(\mathbf a-\mathbf g)+b_a+n_a$$

- An accelerometer at rest shows $+9.8$ upwards: it feels the table pushing, not gravity pulling. It measures attitude (roll, pitch) as soon as you do not accelerate.
- Biases drift slowly. A constant accelerometer bias $b$ gives $\frac12bt^2$ of position error. A gyro bias tilts the gravity vector: $\frac16g\,b_g\,t^3$.
- In the demo of chapter 12, with ordinary biases (0.01 rad/s, 0.05 m/s²): 5 cm after 1 s, 2.5 m after 5 s, **144 m after 20 s**.

So an IMU is excellent for a tenth of a second, useful for a second, and useless alone for a minute. Lidar and camera are the opposite. That is why they are fused.

## Wheels
Cheap, smooth, and wrong when wheels slip, when carpets shift, or when the robot is lifted. Good for the prediction; dangerous as a hard constraint.

| | good at | fails at |
|---|---|---|
| lidar | metric geometry, dark | corridors, glass, fields |
| camera | texture, recognition, cheap | darkness, blur, blank walls, scale |
| IMU | fast motion, up direction | everything longer than seconds |
| wheels | straight indoor driving | slip |

## Clocks: the forgotten calibration

- **Stamp of what?** Start, middle or end of the exposure or sweep; or arrival at the computer, which adds a random delay.
- **Offset between sensors.** Turn the rig by hand about one axis and compare the angular speed from the gyro with the speed from scan matching or images. Shift one against the other until they fit best (cross-correlation). A few ms are achievable.
- Better: hardware triggers or PTP. Best: estimate the offset online and *watch* it.

### Case: a clock that was not a clock
The Intel log of 2001 is a benchmark classic. Its time stamps contain jumps: messages were stamped in bursts. Scan matching sees perfect motion, and a system that interpolates odometry by time gets nonsense. We rebuilt the clock from the message count (one message every so many milliseconds), and the odometry then fitted. A second log had wheel odometry that froze and later jumped to catch up. A user of our benchmark noticed it by common sense: "a robot cannot turn 86° between two scans". *Check physical plausibility first: speed, turn rate, acceleration.*

### Case: a ground truth that is early
The stairs recording's ground truth is stamped 50–60 ms before the lidar. Correcting the *IMU* by that offset, because gyro and ground truth disagreed, made one system diverge by 285 m. Compare sensors with each other, never with a reference you have not checked.

## A five-minute audit for any new recording
1. Counts and rates per sensor; the largest gap; stamps out of order.
2. IMU at rest: $\|a\|\approx9.8$, on the axis you expect; gyro near zero.
3. Turn rate from the gyro against scan matching: same sign, same size, no delay.
4. Range histogram: how many points are nearer than your minimum range? In a stairwell it was 77 %.
5. Play it. Look.

## Mirror
| | |
|---|---|
| project code | `lio/tools/diagnose.py audit`; `scripts/freiburg_reader.py` (`rebuilt_clock`); the odometry module (freezes, jumps) |
| experiments | `docs/diagnosis.md`, `docs/odometry_module.md` |
| what it taught us | the audit takes minutes and has explained more failures than any new algorithm |
