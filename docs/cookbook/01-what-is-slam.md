# 1. What SLAM is

*Level: beginner. Needs: nothing. Code: none.*

## The problem in one picture

You wake up in a building you have never seen, with your eyes covered. You may walk, and at each step you may touch the walls around you. Draw a
map of the building, and mark where you are on it.

- With a map, finding yourself is easy: compare what you touch with the map. That is **localization**.
- With your exact path, drawing the map is easy: put every touched wall where you were. That is **mapping**.
- You have neither. Each needs the other. Doing both at once is **SLAM**: simultaneous localization and mapping.

## Why it is hard: errors add up

A robot knows its motion only approximately. Suppose each metre walked adds an independent position error of 1 cm. After 100 m the error is about
$\sqrt{100}\cdot 1 = 10$ cm. That is mild. A **heading** error is worse, because it bends everything that follows: with a heading error of
$\theta$, a straight walk of length $L$ ends $L\theta$ to the side. One degree over 100 m is 1.7 m.

This is measured, not theory. On the Intel Research Lab log (a real robot, 45 minutes, 508 m), the wheels alone give this map (left):

![Wheel odometry, scan matching and loop closure on the Intel log](figures/ch10_intel.png)

| estimate | mean position error between related poses |
|---|---|
| wheels only | 737 cm |
| + matching each laser scan to the recent map | 19.7 cm |
| + recognising known places (loop closure) | **1.8 cm** |

By chapter 10 you will have written the program that makes the right-hand map. It has about 200 lines.

## The three ideas that solve it

1. **Odometry**: measure small motions precisely, by comparing what the sensor sees now with what it saw just before. Errors still add up, slowly.
2. **Loop closure**: recognise a place seen earlier. This gives one strong statement: "I am where I was 20 minutes ago".
3. **Global estimation**: change the *whole past path* so that all statements agree as well as possible. The path bends back; the map becomes sharp.

Almost every system in this book is these three ideas, with different sensors and different mathematics.

```
sensors ──► front end ──────────► back end ──────► path + map
            odometry,             finds the path that
            loop detection        fits all statements
            (what matches what?)  (given the matches)
```

The **front end** turns data into statements ("pose 7 is 1.02 m ahead of pose 6", "pose 90 sees the same corner as pose 12"). The **back end** is
estimation. A false statement from the front end is worse than a missing one; chapter 22 is about that.

## Some history, to place the names you will meet

| years | idea | example |
|---|---|---|
| 1986–2003 | one filter holds the robot and all landmarks | EKF-SLAM (chapter 6) |
| 2002–2007 | particles, each with its own map | FastSLAM, GMapping |
| 1997, 2005– | keep the whole path, solve sparse least squares | graph SLAM, g2o, GTSAM (chapter 9) |
| 2007 | tracking and mapping in two threads | PTAM (chapter 18) |
| 2014 | real-time 3-D lidar odometry | LOAM (chapter 11) |
| 2015–2021 | camera systems that work out of the box | ORB-SLAM, DSO, VINS-Mono (chapters 17–19) |
| 2020–2024 | lidar and IMU fused tightly | LIO-SAM, FAST-LIO2, GLIM (chapter 13) |
| 2021– | networks replace the front end, not (yet) the estimation | DROID-SLAM, MASt3R-SLAM (chapter 20) |
| 2021– | maps you can render | iMAP, SplaTAM, MonoGS (chapter 21) |

## What "good" means

There is no single number. Ask for: accuracy (chapter 24), whether it ever fails, delay, computer cost, and what happens in the bad places: a long
corridor, a stairwell, a dark room, a crowd. A system that is 1 cm better on average and gets lost once a week is worse.

## Exercises
1. A robot's heading error grows by 0.1° per metre. How far off is it to the side after 50 m? (Integrate $\theta(s)=0.1°\cdot s$: about 2.2 m.)
2. Why can no amount of odometry quality remove the need for loop closure in a long run? And when is loop closure useless? (No revisit.)

## Mirror
| | |
|---|---|
| project code | the whole of slam-dev; start at its `README.md` |
| experiment | `code/ch10_slam2d.py` on the Intel log |
| what it taught us | the wheels alone are 400 times worse than the final map |
