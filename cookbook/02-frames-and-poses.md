# 2. Frames and poses

*Level: beginner. Needs: vectors, sine and cosine. Code: [`code/lie.py`](code/lie.py), the helpers of [`code/ch10_slam2d.py`](code/ch10_slam2d.py).*

More SLAM bugs come from this chapter than from all the others together.

## Coordinates need an owner

"The door is at (2, 1)" means nothing until you say *in whose coordinates*. A **frame** is an origin plus axes. Typical frames:

- `W` world (or map): fixed, usually where the robot started.
- `B` body: moves with the robot.
- `L`, `C`, `I`: the lidar, the camera, the IMU, screwed to the body.

## A pose is a change of coordinates

In the plane, a robot at $(x, y)$ with heading $\theta$. A point $p^B$ seen by the robot is in the world at

$$p^W = R\,p^B + t,\qquad R=\begin{bmatrix}\cos\theta&-\sin\theta\\ \sin\theta&\cos\theta\end{bmatrix},\quad t=\begin{bmatrix}x\\y\end{bmatrix}.$$

Put $R$ and $t$ into one matrix and use homogeneous coordinates $(p, 1)$:

$$T_{WB}=\begin{bmatrix}R&t\\0&1\end{bmatrix},\qquad p^W=T_{WB}\,p^B.$$

**This book's convention:** $T_{AB}$ takes points from frame $B$ to frame $A$. It is also "the pose of $B$ in $A$". Read indices like dominoes:

$$T_{WL}=T_{WB}\,T_{BL},\qquad T_{AB}^{-1}=T_{BA},\qquad T_{B_1B_2}=T_{WB_1}^{-1}T_{WB_2}.$$

The last one is the most used formula in SLAM: the motion from pose 1 to pose 2, seen from pose 1. If inner indices do not match, the
expression is wrong. That check costs nothing and finds most mistakes.

Example: robot at $(3,0)$ facing up ($90°$), a wall point 2 m ahead: $p^B=(2,0)$. Then $p^W=(3,0)+(0,2)=(3,2)$. Draw it.

## The order matters

"Go 1 m, then turn 90°" is not "turn 90°, then go 1 m". $T_1T_2\neq T_2T_1$. Composition on the **right** is a motion in the robot's own frame, on the
**left** a motion of the world.

## Three dimensions

The same matrix, with a $3\times3$ rotation: $R^\top R=I$, $\det R=1$. Nine numbers, three degrees of freedom. Ways to write one:

| | numbers | good for | trouble |
|---|---|---|---|
| roll, pitch, yaw | 3 | showing to people | at pitch ±90° two angles do the same (gimbal lock); a dozen different orders exist |
| rotation matrix | 9 | applying to points | drifts away from orthonormal after many products |
| unit quaternion | 4 | storing, interpolating | $q$ and $-q$ are the same rotation; `xyzw` or `wxyz`? |
| rotation vector | 3 | small changes, optimisation (chapter 5) | wraps at 180° |

Numerical drift is real: in our own code, multiplying a pose with its own inverse and the next motion amplified the non-orthonormal part about 2.4
times per sweep until the program re-projected its rotations (`orthonormalized` in `se3.hpp`).

## The fixed transforms: extrinsics

$T_{BL}$, "where is the lidar on the robot", is called the **extrinsic calibration**. It is constant, and it is often wrong. Checks that take minutes:

- Which way is up? Average the accelerometer at rest: it must show about $+9.8$ on the axis that points up.
- Turn the robot by hand to the left. The gyro's vertical axis and the lidar's estimated yaw must both increase, by the same amount.
- Plot one scan in the body frame. Is the wall in front really in front?

## Time is a coordinate too

A pose without a time is not a measurement. Two sensors with clocks 50 ms apart, on a robot turning at 100 °/s, disagree by 5°. Every stamp needs an
answer to: *stamp of what?* The start of the lidar sweep, its middle, its end, or the arrival of the message? See chapter 8.

## Case: three real frame errors from this project
- **An IMU mounted backwards.** On a Husky recording the IMU is turned by 180° about the vertical. Our reader ignored the rotation in the
  recording's metadata. On handheld data (parallel axes) nothing was wrong, so nobody noticed until a second robot was tried.
- **A ground truth with a tilted body.** The published ground truth of Newer College is tilted by about 0.5–0.8° against the IMU. Positions are fine; relative
  poses at 30 m distance were off by 40 cm. We first blamed our loop closures. See [chapter 25](25-case-studies.md).
- **Stamps of the middle of a sweep** scored as if they belonged to its start cost 1 cm at walking speed.

## Exercises
1. The robot moves from $T_{WB_1}$ to $T_{WB_2}$. A point has coordinates $p$ in $B_1$. Write its coordinates in $B_2$.
2. The lidar gives $T_{L_1L_2}$. Write the body's motion $T_{B_1B_2}$. (Answer: $T_{BL}\,T_{L_1L_2}\,T_{BL}^{-1}$. Not just $T_{L_1L_2}$: a turning body makes an off-centre
   sensor travel.)
3. Show that the average of 359° and 1° is not 180°. How would you average headings? (Average the unit vectors.)

## Mirror
| | |
|---|---|
| project code | `lidar3d_slam/cpp/include/l3d/se3.hpp`; `io.hpp` (`ImuRotation`); `lio/tools/ate.py` |
| experiment | `lio/tests/test_slam3d_live.py` runs a recording whose IMU is turned by 180° |
| what it taught us | apply every extrinsic in the reader, once, and test with a robot whose axes are *not* parallel |
