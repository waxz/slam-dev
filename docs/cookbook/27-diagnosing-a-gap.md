# 27. Diagnosing a gap to the baseline

*Level: PhD. Needs: chapters 9, 12, 14, 24. Tool: `lio/tools/gap.py`. Case: `docs/cases/gap_math_hard.md`.*

Your system works. The baseline is 7 mm better. Now what? A *failure* shouts; a *gap* whispers, and every fault of your measuring is louder than it. This chapter is a method that was built by failing at one such gap, three times.

![Errors of five systems on math-hard, and where ours leaves GLIM's](figures/ch27_gap.png)

## The nine steps, and the mistake behind each

**1. What is the reference good for?** Compare its orientation with the consensus of several systems. Ours was tilted by 0.5–1.0° and noisy. *Mistake it prevents:* expressed in that orientation, an estimate with **exact positions** showed 8.4 cm of vertical drift in 5 s. Ours showed 8.3.
Use what is sound (here positions), and take world orientation from the systems' consensus.

**2. Same instants.** Poses at mid-sweep, a reference at sweep starts, 50 ms apart, on a shaking hand. *Mistake:* linear interpolation of 10 Hz poses added 2 cm of false horizontal drift per 5 s. Let the gyro shape the motion between poses.

**3. Is the gap larger than the noise?** All runs of both. Of our four recordings, two had a gap at all.

**4. Shared or own?** Write each system's error as

$$e_k(t)=\underbrace{s(t)}_{\text{shared}}+\underbrace{o_k(t)}_{\text{own}},\qquad s\approx\text{mean error of the other, differently built systems}.$$

The shared part is the reference, the sensor or its calibration. On *quad-easy* it is 6.9 of 7.0 cm. Nobody can improve that by a better algorithm; and a method that "improves" it is fitting the reference. In the figure, all five jump by 8 cm at 104 s: the reference does.

**5. Episodes, not averages.** Lay A on B *robustly* (an ordinary fit spreads one bump over the path) and find where they part by more than the noise. Squared error adds up over time, so each episode has a **share of the gap**. Here: two episodes of 30–40 s, vertical, 84 %.

**6. Three questions to each episode.**
- *Is it a cause?* **Repair:** give A B's positions there; does the gap close? **Spoil:** give B A's; does it open? A cause does both.
- *Who else has it?* The cheapest clue of all. FAST-LIO2 had the same bump (slope 1.0), GLIM's two odometries nothing (0.0). A system that shares your error shares the design property behind it.
- *Place or time?* If the offset returns when the robot returns, the **map** is warped. If not, the **motion** drifts. We found one of each, on different recordings.

**7. Mechanism.** Split the effect physically. A height change comes from tilt (angle × distance walked) or from the matching. Ours: −7.3 cm by tilt, +0.9 by matching. Then the **oracle**: turn A's steps by B's tilt. 5.45 → 4.64 cm. And the opposite sign: 7.26. If the wrong sign helped too, the test would be worthless.

**8. Conditions.** What was special there? Here: new terrain, 13–26 m from any earlier path.

**9. Variants, judged inside the episodes.** We ran 22, one change each:

| | total error | the two episodes |
|---|---|---|
| as it is | 5.4 | 6.1, 4.9 |
| finer map | 5.3 | 9.1, 2.2 |
| coarser filter | 5.3 | 5.0, 3.7 |
| 5 neighbours | 5.5 | 7.6, 1.7 |
| looser planes | 5.8 | 8.4, 2.2 |

The total hardly moves while the episodes swing by a factor of five and trade places. **Tuning on the total would have crowned a lucky winner.** And the 17 runs that still worked (under 6.5 cm) kept the same bias, −7.8 ± 1.8 cm: it is not scatter. (Four of the six bad ones lost the first episode and gained worse errors elsewhere. We have not explained why; do not hide such a row.)

## Reading the result

| you find | it means | do |
|---|---|---|
| gap inside the noise | nothing to explain | stop |
| error mostly shared | reference, sensor, calibration | better reference, or another recording |
| episode in all but the baseline | the baseline has an idea you lack | study the idea |
| episode only in you | a defect of yours | bisect your options |
| episode in a family | a property of the family | change the design, not a parameter |
| tied to a place | map warp | loops, map building, weights |
| variants scatter around zero | weakly held quantity | add information |
| variants share the bias | systematic | find the mechanism |

## From diagnosis to cure: check the budget first
The accelerometer sees our tilt error (correlation 0.78 and 0.71), and we do not use it. Obvious cure? We asked how good it must be: simulated tilt noise of 0.05° leaves 4.8 cm, 0.10° 5.2, 0.13° 5.6 (nothing gained). The accelerometer gives 0.10–0.12°. So a simple filter added
afterwards should struggle, and it did: worse on this recording in all twelve settings tried. Fitted offline over the whole run it reaches 4.8 cm. *The information exists; it needs an estimator that weighs it against the lidar and learns the bias*: chapter 13's filter.

A failed cure with a known reason is a result. It took an hour; building it into the C++ system first would have taken days.

## The second cure, and the sixth recording
The accelerometer's tilt was not used up by one failed filter. The question changed from *how strongly* to *how late*: the same small filter, allowed to look 20 s ahead before it judges a pose, improves all five recordings, math-hard from 5.2 to 4.7 cm. At 5 s it still does harm. Noise falls with time, the drift grows with it; somewhere between lies the delay that pays.

Then the recording nobody had opened, with the rules written first: 5.53 → 5.62 cm. **Worse, a little, three times out of three.** Five of five had looked like proof. They were the five on which the idea had grown. The option stays in the program, off.

*Lesson:* the number of recordings on which something helps counts only those that had no part in making it.

## Controls
- **Synthetic systems with a planted error.** The tool must find it, and nothing when there is none (`lio/tests/test_gap.py`). These tests caught two faults of the tool: alignment smearing, and an accelerometer bias that imitated the tilt because it had no prior (compare chapter 17's exposure trap).
- **Recordings without the effect.** On the quads the tool says "not tilt".
- **An oracle that must work.** When a cure fails, feed it the truth. If even that fails, the code is wrong; if it works, the idea's input is.

## Limits
The baseline is not the truth. "A differs from B" becomes "A is wrong" only through the reference's positions. With one baseline, a shared property of A and the reference is invisible. Use at least three differently built systems.

## Exercises
1. Two systems have the same ATE. Can one still be worth studying against the other? (Look at their own parts and at where they differ.)
2. Why does splicing *relative* motion fail for a system that matches against its map?
3. Run `gap.py` with FAST-LIO2 as A. Which episodes does it share with slam3d, and which are its own?

## Mirror
| | |
|---|---|
| project code | `lio/tools/gap.py`, `lio/tests/test_gap.py`, `lio/tools/diagnose.py` (`decompose` corrected) |
| experiments | `lio/cases/gap_ncd_math_hard.json` and three quads; `docs/cases/gap_math_hard.md` |
| what it changed | drift numbers in older reports were partly the reference's; `l3d/level.hpp` (`slam3d --level`), off by default |
