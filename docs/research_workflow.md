# Research workflow: from a problem to a conclusion

For any change meant to improve a method (a new back end, matcher, map). Not for bug fixes. Each stage answers one question, leaves one
written result, and has a gate. **No production code before gate 5.** Scripts that only measure existing outputs are allowed earlier.

One case file per problem, `docs/cases/<name>.md`, is filled in stage by stage. The first is
[cases/backend3d.md](cases/backend3d.md).

| # | stage | question | written result | gate to pass |
|---|---|---|---|---|
| 0 | Frame | What is to improve, by how much, and is there room? | target, metric, headroom table | the gap is larger than the noise, and the target was reproduced here |
| 1 | Audit | Are the data, the scoring and the baseline sound? | audit report | every baseline reproduced, or the mismatch explained |
| 2 | Observe | When, where and in which component does the error arise? | error over time, numbers per state variable | the failure is located in time and component |
| 3 | Attribute | Which part causes it? | hypotheses, each with a test that could refute it | one cause confirmed by acting on it |
| 4 | Survey | Who has solved this, and how? | comparison table, options | options ranked, "why has nobody done this" answered |
| 5 | Plan | What would count as success or failure? | benchmark, milestones, stop rules, **frozen before results** | the user agrees |
| 6 | Prove | Does the idea work where the answer is known? | proof of concept on small data | beats the baseline there, breaks no control |
| 7 | Build and measure | Does it hold on full and unseen data? | benchmark with ablations | the criteria of stage 5 |
| 8 | Conclude | What do we know now? | conclusion, limits, negative results | adopted, or closed with the reason |

A failed gate sends the work back, usually to stage 3. Closing a case with "not worth it" is a valid result.

## The stages

### 0. Frame
- State the target as numbers per recording, not "better".
- **Headroom:** the gap to the best system on each recording, next to the run-to-run noise. No gap, no work.
- **Our own record first:** search `docs/` for earlier attempts, including failed ones.
- Reproduce the target here. A published number we cannot reproduce is a reference, not a target.

### 1. Audit
- Recording: clocks, gaps, extrinsics, saturation (`lio/tools/diagnose.py audit`, [diagnosis.md](diagnosis.md)).
- Scoring: same alignment, same ground-truth poses and same frame for every system. State how accurate the ground truth is.
- Configuration: the settings as run, not as intended. Same tuning effort for ours and the baseline.

### 2. Observe
- Plot the error over time, split into horizontal, vertical, heading and tilt. One ATE number hides where the error is.
- Log the internal state with numbers: residuals, information along the weakest direction, constraints accepted and rejected.
- Measure each constraint against the truth, before and after the step under study.
- Include a recording where nothing fails, as the control.

### 3. Attribute
- **Swap one component at a time** between our system and the baseline. This shows which part carries the gap.
- **Replace the part with a perfect one** (ground-truth constraints). If a perfect part gains little, stop: it is not the bottleneck.
- Write each hypothesis with its prediction and with the result that would refute it.
- Correlation ranks causes; only acting on one confirms it.

### 4. Survey
- Take the keywords from the confirmed cause, not from the name of the module.
- Read the paper **and** the code. Note settings the paper does not state.
- One row per method: idea, assumptions, reported gain **and on what data**, cost (time, memory, GPU), limits, licence, code available.
- Consider the options in this order, and say why a cheaper one is not enough:
  1. a setting of what we have;
  2. the baseline's component as it is;
  3. its idea in our code;
  4. a combination;
  5. something new.
- **If it looks new, ask why nobody does it.** Usual answers: tried and failed, too costly at the time, a hidden assumption, nobody had
  this problem, or we searched for the wrong words. "We found nothing" is the weakest of these.

### 5. Plan
- **Criteria before results:** metric, recordings, number of runs, thresholds, stop rules. Date the file and do not edit them afterwards.
- **Split the data:** development (tune freely), validation (choose between variants), held out (used once, at the end). A held-out
  recording that has been scored becomes validation data for the next question.
- Every milestone has a number, a baseline to compare with, and what happens if it is missed.

### 6. Prove
- Cheapest test first, and none starts before the previous one passes:

  | level | data | shows |
  |---|---|---|
  | A | synthetic, exact answer known | the mathematics is right |
  | B | stored inputs of the part under study, with injected errors | it corrects a known error, and leaves a correct input alone |
  | C | the shortest real stretch that **contains the failure** | it works on real noise |
  | D | full development recordings | it is worth building |

- The stretch must contain the condition. A short clip without a revisit says nothing about a back end.
- Prototype in the quickest form. It is allowed to be thrown away.

### 7. Build and measure
- Change one thing at a time; every new part gets an ablation (with and without it).
- Report median and range over repeated runs or small input changes, failures counted separately, and time and memory.
- Compare on the same machine with the same scoring; quote published numbers in a separate row.
- Then run the held-out data once, with binary, settings and plan frozen.

### 8. Conclude
- Answer the question of stage 0 with the numbers, then say what was not tested.
- Record what failed and why, so that nobody repeats it.
- Adopt (default on), keep as an option, or remove.

## Why these rules: what went wrong here before

| rule | what happened without it |
|---|---|
| noise before settings | `map.res=0.1` was recommended from single runs; repeats showed the gain was within the spread |
| repeated runs show the cause | the same repeats exposed two real errors in the matcher and the gyro timing (math-hard 2.79 → 0.056 m) |
| locate in time and component first | a day of configuration and clock checks missed GLIM's stairs failure; the split by component found it in seconds |
| measure constraints against the truth | aligning sub-map pairs in 2-D looked right and made corridors worse: 5.3 cm error after, 2.4 cm before |
| reproduce the target | GLIM's published stairs result (0.046 m) is not reached by its released defaults (1.8–2.3 m here) |
| check plausibility with the user | an "86° between scans" was an odometry fault, which the user spotted |
| held-out data | all slam3d settings were chosen on three recordings; two unseen ones showed that they carry over |

## The proposed workflow, evaluated

The proposal: audit, analysis over time, numeric state, keywords, survey, comparison, proof of concept, demo data, milestones, conclusion.

**Kept as proposed:** observing before searching; numbers for every state; the survey with benefit, cost and limits; "why does nobody use
it"; reuse of the best baseline as a full option; a small demo before long runs.

**Changed:**

| change | reason |
|---|---|
| added stage 0, headroom | effort can go into a part that is not the bottleneck |
| added stage 3, attribution | observing shows *where* it fails, not *what* causes it, and the keywords depend on the cause |
| benchmark and milestones moved **before** the proof of concept | criteria written after a result bend towards it |
| demo data must contain the failure, with known answers and a control | a clean demo passes any method |
| added held-out data, repeats and ablations | needed to claim an improvement and to say which part made it |
| added stop rules | without them a weak idea is tuned instead of dropped |

**Its cost:** stages 0 to 5 delay the first code. For a small, reversible change, use stages 0, 3, 5 and 7 only, in a few lines each.
