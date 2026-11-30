# 1.05 — Step and ramp tracking

## What's new

A longer **test card**. In flight testing, a test card is a fixed list of
maneuvers that the pilot flies in order. This card has steps, a slow pitch-up
**ramp** (a command that changes at a steady rate), a hold, a pitch-down ramp, and a fast **doublet**: a quick step up, a
quick step down, and a return to level.

| Time | Command $`\theta_{cmd}`$ |
|---|---|
| 0 to 3 s | 0° |
| 3 to 8 s | +4° |
| 8 to 13 s | −2° |
| 13 to 21 s | ramp from −2° up to +8° (1.25°/s) |
| 21 to 25 s | +8° |
| 25 to 31 s | ramp from +8° down to −4° (2°/s) |
| 31 to 34 s | −4° |
| 34 to 36 s | +3° (doublet) |
| 36 to 38 s | −3° (doublet) |
| 38 to 40 s | 0° |

And a new rule: an **elevator budget**. A real aircraft can move its elevator
only a limited angle, so you must stay within **15°**.

This chapter is about **tuning**: trading tracking accuracy against how hard
the controller works. **Tracking** means following a command that changes.

## Observe first

```
flightlab new 1.05
flightlab run 1.05
flightlab grade 1.05
```

Your 1.04 controller probably tracks well, but it uses more than 15° of
elevator on the doublet. Look at the **Elevator** plot.

## Why it behaves this way

No new physics. This chapter is about trade-offs:

- A step command is instant. A P term reacts with an instant elevator jump of
  $`K_p \times \text{step}`$. The 7° step into the doublet (from −4° to +3°)
  with $`K_p = 3`$ asks for 21° of elevator, which is over budget.
- During a **ramp**, the command keeps moving. The controller needs a small
  error to keep the elevator moving with it. More gain means less lag, but more
  gain means bigger elevator jumps on steps.
- The grader measures the **root mean square (RMS) error**, the typical size
  of the error over the card. It starts after the first second, so the
  starting angle does not count. $`T`$ is the length of the card (40 s):

```math
e_{RMS} = \sqrt{\frac{1}{T-1}\int_1^T e^2\,dt}
```

## Your task

Retune $`K_p`$, $`K_i`$ and $`K_d`$ to pass every check. Keep a table of what you
tried: gains → RMS error, overshoot, max elevator. Plotting the trade-off is
part of the exercise.

## Pass criteria

`flightlab grade 1.05` flies 15 runs:

- 8 runs of **Test card**: the test card in What's new (40 s)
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
| Weak tail and high $`C_{m_0}`$ | Test card | tail −10 %, $`C_{m_0}`$ +25 % | 0.05 | −0.486 | −11.16 | −1.01 | – |
| Weak tail and low $`C_{m_0}`$ | Test card | tail −10 %, $`C_{m_0}`$ −25 % | 0.03 | −0.486 | −11.16 | −1.01 | – |
| Strong tail and high $`C_{m_0}`$ | Test card | tail +10 %, $`C_{m_0}`$ +25 % | 0.05 | −0.74 | −13.64 | −1.234 | – |
| Strong tail and low $`C_{m_0}`$ | Test card | tail +10 %, $`C_{m_0}`$ −25 % | 0.03 | −0.74 | −13.64 | −1.234 | – |
| Weak tail and nose-up kick | Kick while level | tail −10 % | 0.04 | −0.486 | −11.16 | −1.01 | nose-up at 4 s |
| Weak tail and nose-down kick | Kick while level | tail −10 % | 0.04 | −0.486 | −11.16 | −1.01 | nose-down at 4 s |
| Strong tail and nose-up kick | Kick while level | tail +10 % | 0.04 | −0.74 | −13.64 | −1.234 | nose-up at 4 s |
| Strong tail and nose-down kick | Kick while level | tail +10 % | 0.04 | −0.74 | −13.64 | −1.234 | nose-down at 4 s |

### What the grader checks

A **hold** is a stretch of at least 3 s where the commanded pitch stays the same. In the last second of every hold, the aircraft must meet these checks:

| Check | Need | Meaning |
|---|---|---|
| On command: steady-state error | ≤ 0.2° | The average size of the error $`\theta_{cmd} - \theta`$ is small. |
| Trimmed: pitch rate | ≤ 1°/s | The nose no longer moves up or down. |
| Stable: pitch swing | ≤ 0.5° | The highest θ minus the lowest θ is small: no oscillation and no drift. |

The grader also checks each step and the whole run:

| Check | Need | Meaning |
|---|---|---|
| Overshoot | ≤ 10 % | After each step of 1° or more, how far θ goes past the new command, as a percentage of the step. |
| Settling time | ≤ 1 s | After each step of 1° or more into a hold: the time from the step until θ stays inside a band around its final value. The band is ±5 % of the step, and at least ±0.25°. The final value is the average θ in the last second of the hold. |
| RMS tracking error | ≤ 0.9° | The root-mean-square error over the whole run, after the first second. |
| Max elevator used | ≤ 15° | The largest elevator deflection during the run. |

Each check uses the worst value from all the runs.

### If a check fails

1. Read the grader's report. It names the run with the worst value, and the values that the grader chose for that run.
2. Replay that run with `flightlab replay <folder>`. The grader prints the folder at the end of the report.

## Things to try

- Plot your error during the ramps. Is it constant? Why?
- The grader calls `update` 50 times a second. Imagine a lower rate: if
  `update` were called only 20 times a second, which of your terms would
  suffer most? (Chapter 1.09 will
  find out for real.)

## Questions

1. Which check was hardest to satisfy, and what did you trade to
   get it?
2. During the ramp up, is the aircraft ahead of or behind the command? By about
   how much?

**This is the end of the first group of chapters (1.00 to 1.05).** Next up
(chapter 1.06): what happens when
the elevator physically can't go past its limit.
