# 1.04 — Integral action

## What's new

The On command check gets strict: steady-state error **≤ 0.2°**. Your PD
controller can't get there without enormous gain. You'll add an **integral
(I) term** that removes the error entirely.

## Observe first

```
flightlab new 1.04
flightlab grade 1.04
```

Your 1.03 controller fails the On command check.

## Why it behaves this way

The **integral** of the error adds up how much error there has been, and for
how long:

```math
I(t) = \int_0^t e(\tau)\,d\tau \quad\approx\quad I_{k} = I_{k-1} + e_k\,\Delta t
```

$`\tau`$ is the time inside the integral, from 0 to now. Your code uses the
form on the right: at each update $`k`$, it adds the error $`e_k`$ times the
time step $`\Delta t`$ (the `dt` argument of `update`).

Your controller now has proportional, integral and derivative action. It is
a **proportional-integral-derivative (PID) controller**. Its equation is:

```math
\delta_e = -\left(K_p\,e + K_i \int e\,dt\right) + K_d\,q
```

**Why it works:** suppose the aircraft settles with a small error. The integral
keeps growing, which keeps moving the elevator. So the aircraft can stay settled
*only* when the error is exactly zero. The **integrator** (the part of the
controller that adds up the error) automatically finds the
trim elevator you calculated by hand in 1.01, at every pitch angle.

**Memory.** This is the first controller that needs to remember something
between calls. Store the integral on `self`, and reset it in `reset()` so each
run starts fresh. The grader calls `reset` once before each run. You can ignore
its `info` argument, which describes the chapter setup:

```python
def reset(self, info):
    self.integral = 0.0

def update(self, observations, dt):
    error = ...
    self.integral += error * dt
```

## Your task

Add the integral term. Start with a small $`K_i`$ (about 1) and increase it.
Log the integral with `self.log("integral", self.integral)` and watch it
settle to a constant. Once the error and $`q`$ are zero, the elevator is just
$`-K_i \times`$ that constant: the integrator has found the trim elevator!

## Pass criteria

`flightlab grade 1.04` flies 15 runs:

- 8 runs of **Pitch steps**: the same steps as 1.02 (level, +5°, −3°)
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
| On command: steady-state error | ≤ 0.2° | The average size of the error $`\theta_{cmd} - \theta`$ is small. |
| Trimmed: pitch rate | ≤ 1°/s | The nose no longer moves up or down. |
| Stable: pitch swing | ≤ 0.5° | The highest θ minus the lowest θ is small: no oscillation and no drift. |

The grader also checks each step:

| Check | Need | Meaning |
|---|---|---|
| Overshoot | ≤ 10 % | After each step of 1° or more, how far θ goes past the new command, as a percentage of the step. |
| Settling time | ≤ 1 s | After each step of 1° or more into a hold: the time from the step until θ stays inside a band around its final value. The band is ±5 % of the step, and at least ±0.25°. The final value is the average θ in the last second of the hold. |

Each check uses the worst value from all the runs.

### If a check fails

1. Read the grader's report. It names the run with the worst value, and the values that the grader chose for that run.
2. Replay that run with `flightlab replay <folder>`. The grader prints the folder at the end of the report.

## Things to try

- Very large $`K_i`$: what happens to overshoot?
- Kick the aircraft and watch the integral. Does it change?
- Change the airspeed mid-run with the wind tunnel slider. The trim elevator
  doesn't depend on airspeed here, but does the response look the same at
  30 m/s and 70 m/s? (Keep this in mind for chapter 1.14.)
- Tilt the air with a flow angle step. Try it with your 1.03 controller first:
  with P or PD, a flow angle change leaves a lasting pitch error. Then try it
  with PID.

## Questions

1. After the step to +5°, what value did your integral settle to? Multiply by
   $`-K_i`$ and compare with the trim elevator from 1.01's equation at
   θ = +5°.
2. Why does integral action make overshoot worse as $`K_i`$ grows?
3. What do you think happens to the integral if the elevator can't move far
   enough to fix the error? (You'll find out in chapter 1.06.)
