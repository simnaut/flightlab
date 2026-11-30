# 1.03 — Damping

## What's new

The same pitch steps as 1.02. The **overshoot** limit drops from 60 % to 10 %,
and the grader also checks **settling time**: the time until θ stays close
to its final value. At every gain that passes 1.02,
a P controller overshoots each step by about half of the step, and then the
aircraft oscillates. In this chapter you add **damping** to stop the
oscillation.

**New in the viewer:** a **pitch rate** plot (q, in deg/s) and `q` in the
readout.

## Observe first

```
flightlab new 1.03
flightlab grade 1.03
```

Your 1.02 controller probably passes the On command check, but fails the
Overshoot and Settling time checks.

## Why it behaves this way

Put your P controller into the stand's equation of motion. If you ignore the
constant terms, the equation has the form of a mass-spring-damper: a mass on a
spring, with a damper that resists motion, like a car's shock absorber. Two
dots over a symbol mean the second rate of change with time, so
$`\ddot{\theta}`$ is the angular acceleration. The right side holds the
constant terms and the command:

```math
I_{yy}\,\ddot{\theta} + \underbrace{c}_{\text{damping}}\,\dot{\theta} + \underbrace{k}_{\text{stiffness}}\,\theta = \ldots
```

```math
k = \bar{q}S\bar{c}\,\left(|C_{m_\alpha}| + |C_{m_{\delta_e}}|\,K_p\right), \qquad
c = \bar{q}S\bar{c}\,|C_{m_q}|\,\frac{\bar{c}}{2V}
```

The natural frequency $`\omega_n`$ tells how fast the aircraft swings. The
damping ratio $`\zeta`$ tells how fast the swing dies out: at 0 the swing never
stops, and at 1 or more the aircraft does not overshoot.

```math
\omega_n = \sqrt{k / I_{yy}}, \qquad \zeta = \frac{c}{2\sqrt{k\,I_{yy}}}
```

Raising $`K_p`$ raises the stiffness $`k`$, but the damping $`c`$ stays the
same. So $`\zeta`$ **drops**: more overshoot and more oscillation. That's what you saw in
1.02.

The fix is to add damping **with the elevator**: push against the pitch
**rate**. That's **derivative (D) action**. A controller with P and D action is a
**PD controller**:

```math
\delta_e = -K_p\, e + K_d\, q
```

Why $`+K_d\,q`$? If the nose is rising ($`q > 0`$), you want nose-down, which is
positive elevator. You measure $`q`$ directly with a rate gyro (a sensor that measures the
rotation rate)
(`observations.sensors.q`), so there's no need to differentiate the error.

With D action, the damping becomes:

```math
c = \bar{q}S\bar{c}\left(|C_{m_q}|\,\frac{\bar{c}}{2V} + |C_{m_{\delta_e}}|\,K_d\right)
```

A damping ratio around $`\zeta \approx 0.7`$ gives a quick response with only
about 5 % overshoot.

## Your task

Add the $`K_d\,q`$ term. Keep your $`K_p`$ from 1.02, or raise it: the damping
lets you use a higher gain. Then tune $`K_d`$ until each step response is quick
and has little overshoot.

Try calculating $`K_d`$ for $`\zeta = 0.7`$ from the equations above, using the
values in `aircraft/trainer.yaml` ($`V`$ = 55 m/s, $`\rho`$ = 1.225 kg/m³). Then
check it in the sim.

## Pass criteria

`flightlab grade 1.03` flies 15 runs:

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
| On command: steady-state error | ≤ 1.5° | The average size of the error $`\theta_{cmd} - \theta`$ is small. |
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

- A very large $`K_d`$ makes the response **overdamped**: so much damping that
  the response is slow and has no overshoot. What does it look like?
- Kick it with and without D. Compare how fast it stops.
- Plot the two parts separately: `self.log("p_term", ...)`,
  `self.log("d_term", ...)`. Which one does the work right after a step?

## Questions

1. What $`K_d`$ did you calculate for $`\zeta = 0.7`$? What did you end up using?
2. Did adding D change the steady-state error? Why or why not?
3. Real autopilots almost always use a rate gyro for damping instead of
   differentiating the error. Can you think of why? (Hint: what happens to
   $`de/dt`$ at the instant of a step command?)
