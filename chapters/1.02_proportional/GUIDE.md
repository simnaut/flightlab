# 1.02 — Proportional control

## What's new

**Feedback.** In 1.01, your controller returned the same elevator angle at
every update. It never looked at the aircraft, so it was **open loop**. In
this chapter, your controller measures the pitch angle θ at every update and
uses the measurement to choose the elevator angle. This use of the
measurement is called **feedback**, and a controller that uses feedback is
**closed loop**.

Feedback is necessary now, because the commanded pitch angle $`\theta_{cmd}`$
changes during the run.

On a real aircraft, the pilot or the autopilot changes the pitch angle to
climb, to descend and to hold an altitude. An autopilot's altitude hold, for
example, does not move the elevator itself. It calculates the pitch angle that
the aircraft needs and gives that angle as a command to a pitch controller
like yours. You build that altitude loop in Part IV, on top of the pitch
controller from this Part.

In this chapter, the command changes in steps. A **step** is a change from one
value to another at a single instant:

| Time | Commanded pitch angle |
|---|---|
| 0 to 4 s | 0° (level) |
| 4 to 12 s | +5° |
| 12 to 20 s | −3° |

One constant elevator angle holds the aircraft at only one pitch angle, so a
constant elevator cannot follow these steps. Your controller must compare θ
with $`\theta_{cmd}`$. The difference is the **error**. When the nose is below
the command, the controller moves the elevator to raise the nose. When the
nose is above the command, the controller moves the elevator to lower the
nose.

**New in grading:** the aircraft now changes from run to run, like a real
aircraft that never quite matches its data sheet. Your controller must work
for every aircraft in a stated range, not only for the numbers in
`trainer.yaml`. The ranges are in Pass criteria below. `flightlab run`
always flies the aircraft in `trainer.yaml`. Only `flightlab grade` changes
the aircraft.

**New in the viewer:**

- The commanded pitch angle: dashed white in the pitch plot, and `cmd` in the
  readout.
- A **Step** button that advances one controller update.
- A **Speed** box that slows time down.
- **Kick** buttons that give the aircraft a short push, so you can watch your
  controller bring the nose back.
- A plot for each value that you `self.log()`.

## Observe first

```
flightlab new 1.02
flightlab run 1.02
```

Your trim controller from 1.01 holds level until t = 4 s, then ignores the steps
completely.

## Why it behaves this way

As an equation, the error $`e`$ is:

```math
e = \theta_{cmd} - \theta
```

A **proportional (P) controller** sets the elevator in proportion to the error:

```math
\delta_e = -K_p\, e
```

$`K_p`$ is the **proportional gain**: the number of degrees of elevator for each
degree of error.

**Why the minus sign?** If the nose is too low, $`e > 0`$. You need nose-up,
which is **negative** elevator (trailing edge up). Get this sign wrong and the
controller pushes the nose the wrong way. The nose moves further and further
from the command, until the nose reaches the stand's mechanical stop at ±35°. (Try it! Every control engineer has done this.)

**Steady-state error.** Once things settle, a P controller usually doesn't land
exactly on the command. The aircraft settles where the elevator moment balances
the aircraft's own moments. To hold that elevator angle, a P controller needs a
nonzero error, because the elevator angle is $`K_p`$ times the error. Setting $`C_m = 0`$ with your controller's equation gives the steady-state error $`e_{ss}`$:

```math
|e_{ss}| = \frac{\left|\,C_{m_0} + C_{m_\alpha}\,\theta_{cmd}\,\right|}{|C_{m_\alpha}| + |C_{m_{\delta_e}}|\,K_p}
```

Bigger $`K_p`$ gives smaller error. But watch what else happens when you raise
it.

## Your task

Replace the constant elevator with a P controller. Put the gain at the top of
your file, below the `import` line:

```python
KP = 0.5
```

Then change `update`:

```python
error = observations.ref.theta - observations.sensors.theta
self.log("error_deg", error / DEG)      # plot it!
return Command(elevator=-KP * error)
```

`observations.ref.theta` is the commanded pitch angle, and
`observations.sensors.theta` is the measured pitch angle, both in radians.
`self.log` records a value under a name of your choice, and the viewer plots
it.

Start with `KP = 0.5`, then increase it. Watch the **Pitch angle** plot after
each change.

## Pass criteria

`flightlab grade 1.02` flies 15 runs:

- 8 runs of **Pitch steps**: the steps in What's new (level, +5°, −3°)
- 7 runs of **Kick while level**: hold θ = 0 for 12 s; a short push on the nose comes at 3 to 5 s

### The aircraft changes from run to run

A real aircraft never matches its data sheet exactly. So the grader changes the aircraft for each run, within the ranges below.

- Use the numbers in `aircraft/trainer.yaml` for your calculations. They are the middle of each range.
- Make sure that your controller works across the whole range.
- Your controller can't see the values that the grader chose.

| What changes | Range | Middle (`trainer.yaml`) |
|---|---|---|
| Starting pitch angle | −3° to +3° | 0° (the chapter's start) |
| How well the horizontal tail works | 90 % to 110 % of the data sheet | 100 % |
| $`C_{m_0}`$ alone (from the wing shape; no other coefficient changes) | −25 % to +25 % | 0.04 |
| Kick (kick runs only) | a pitching moment of 9500 N·m for 0.1 s, nose-up or nose-down, at 3 to 5 s | no kick |

The horizontal tail makes the aircraft stable, produces its pitch damping, and carries the elevator. So a tail that works less well weakens all three together. The tail's share of $`C_{m_\alpha}`$ is larger than the whole $`C_{m_\alpha}`$, because the wing alone makes the aircraft less stable. So a 10 % change in the tail moves $`C_{m_\alpha}`$ by about 21 %. Together, these changes give the aircraft these pitching-moment coefficients:

| Coefficient | Smallest size | Largest size | `trainer.yaml` |
|---|---|---|---|
| $`C_{m_0}`$ | 0.03 | 0.05 | 0.04 |
| $`C_{m_\alpha}`$ | −0.486 | −0.74 | −0.613 |
| $`C_{m_q}`$ | −11.16 | −13.64 | −12.4 |
| $`C_{m_{\delta_e}}`$ | −1.01 | −1.234 | −1.122 |

The grader picks the values for 7 of the runs at random. Each of these runs has a **seed** number, and the same seed always gives the same values.

The other 8 runs are **worst cases**: fixed combinations at the ends of the ranges, where controllers do worst. The worst cases start at the chapter's starting pitch angle. A dash means the middle value, or no kick.

| Worst case | Run | Changes | $`C_{m_0}`$ | $`C_{m_\alpha}`$ | $`C_{m_q}`$ | $`C_{m_{\delta_e}}`$ | Kick |
|---|---|---|---|---|---|---|---|
| Weak tail and high $`C_{m_0}`$ | Pitch steps | tail −10 %, $`C_{m_0}`$ +25 % | 0.05 | −0.486 | −11.16 | −1.01 | – |
| Weak tail and low $`C_{m_0}`$ | Pitch steps | tail −10 %, $`C_{m_0}`$ −25 % | 0.03 | −0.486 | −11.16 | −1.01 | – |
| Strong tail and high $`C_{m_0}`$ | Pitch steps | tail +10 %, $`C_{m_0}`$ +25 % | 0.05 | −0.74 | −13.64 | −1.234 | – |
| Strong tail and low $`C_{m_0}`$ | Pitch steps | tail +10 %, $`C_{m_0}`$ −25 % | 0.03 | −0.74 | −13.64 | −1.234 | – |
| Weak tail and nose-up kick | Kick while level | tail −10 % | 0.04 | −0.486 | −11.16 | −1.01 | nose-up at 4 s |
| Weak tail and nose-down kick | Kick while level | tail −10 % | 0.04 | −0.486 | −11.16 | −1.01 | nose-down at 4 s |
| Strong tail and nose-up kick | Kick while level | tail +10 % | 0.04 | −0.74 | −13.64 | −1.234 | nose-up at 4 s |
| Strong tail and nose-down kick | Kick while level | tail +10 % | 0.04 | −0.74 | −13.64 | −1.234 | nose-down at 4 s |

### What the grader checks

A **hold** is a stretch of at least 3 s where the commanded pitch stays the same. In the last second of every hold, the aircraft must meet these checks:

| Check | Need | Meaning |
|---|---|---|
| On command: steady-state error | ≤ 1.5° | The average size of the error $`\theta_{cmd} - \theta`$ is small. |
| Trimmed: pitch rate | ≤ 1°/s | The nose no longer moves up or down. |
| Stable: pitch swing | ≤ 0.5° | The highest θ minus the lowest θ is small: no oscillation and no drift. |

The grader also checks each step:

| Check | Need | Meaning |
|---|---|---|
| Overshoot | ≤ 60 % | After each step of 1° or more, how far θ goes past the new command, as a percentage of the step. |

Each check uses the worst value from all the runs.

### If a check fails

1. Read the grader's report. It names the run with the worst value, and the values that the grader chose for that run.
2. Replay that run with `flightlab replay <folder>`. The grader prints the folder at the end of the report.

## Things to try

- $`K_p`$ = 0.5, 1, 2, 4, 8. For each, note the steady-state error and how much
  it overshoots and oscillates after a step. Make a table.
- Flip the sign on purpose and watch it run away.
- Kick it with a high $`K_p`$, then a low one. Compare with the open-loop
  swing in 1.00.
- Run `flightlab replay latest` to watch your last run again, at slow speed
  if you like (use the Speed box).

## Questions

1. Use the formula above with the numbers in `trainer.yaml`. What $`K_p`$
   keeps the steady-state error under 1° at $`\theta_{cmd} = -3^\circ`$? Does the sim agree?
2. Now use the coefficient ranges in Pass criteria. Which end of each range
   makes the error at $`\theta_{cmd} = -3^\circ`$ biggest? What $`K_p`$ keeps the error under
   the grader's 1.5° for that aircraft?
3. As $`K_p`$ grows, the error shrinks. What gets worse?
4. Why can't a P controller alone ever get the error to exactly zero here?
