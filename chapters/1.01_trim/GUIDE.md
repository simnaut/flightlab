# 1.01 — Trim

## What's new

You write your first controller. It's the simplest possible one: a
**constant** elevator angle. Finding the control setting that holds the
aircraft steady is called **trimming**, and every aircraft and every control
system starts from a trim point.

**New in the viewer:**

- The **wind tunnel** panel and the blue air arrow.
- The angle of attack α, in the side view, the readout and the pitch plot.
- A plot of the tunnel air.

## Observe first

```
flightlab new 1.01
flightlab run 1.01
```

Your new file `student/ch01_01.py` returns zero elevator. The aircraft settles
at about +3.7°, not level.

Before you fix that, try the wind tunnel. Drag the blue arrow or use the
sliders:

- Tilt the air with the **flow angle** (up-flow is positive). Watch θ and α
  separate in the pitch plot: α = θ + flow angle. A gust (a sudden change in
  the air that flows over the aircraft) does the same to a real aircraft.
- Each air setting has two choices. **Smooth** changes the air over 1 second.
  **Sudden** changes the air at once, like a sharp-edged gust.
- Change the **airspeed** to 25 m/s, choose **Sudden**, and move the flow
  angle up a few degrees. The sudden gust makes the aircraft swing. Do the
  same at 70 m/s. Does it swing faster or slower?

Press **Reset air** when you're done.

## Why it behaves this way

The aircraft stops rotating when the pitching moment is zero:

```math
C_m = C_{m_0} + C_{m_\alpha}\,\alpha + C_{m_{\delta_e}}\,\delta_e = 0
```

(The $`C_{m_q}`$ term is zero once $`q = 0`$.) You want θ = 0, and on the stand
α = θ. So there's exactly one elevator angle that makes the moment zero at
θ = 0. That's the **trim elevator**.

## Your task

Your controller is a class in `student/ch01_01.py`. Its `update` method is
the part that the harness calls 50 times a second, and it returns the
elevator angle. Make `update` return a constant elevator that holds θ = 0. In this chapter the
commanded pitch $`\theta_{cmd}`$ is always 0. Find the value two ways:

1. **By experiment:** `flightlab run 1.01 --manual`, and adjust the slider until
   the nose stays level.
2. **By calculation:** solve the $`C_m`$ equation above for $`\delta_e`$, using
   the numbers in `aircraft/trainer.yaml`.

Do they agree? Then put it in your controller:

```python
return Command(elevator=0.0 * DEG)   # your value here
```

`Command` holds the elevator angle that your controller asks for, in radians.
`DEG` converts degrees to radians: `2 * DEG` is 2° in radians. Both come from
the template.

Check your result:

```
flightlab grade 1.01
```

## Pass criteria

`flightlab grade 1.01` flies 3 runs of **Hold level**: hold θ = 0 for 20 s, from a random starting angle.

The aircraft and the tunnel stay the same in every run. Only the starting pitch angle changes, from −5° to +5°. A constant trim elevator has exactly one correct value, and in this chapter you find it. From 1.02 on, the aircraft also changes from run to run.

### What the grader checks

A **hold** is a stretch of at least 3 s where the commanded pitch stays the same. In the last second of every hold, the aircraft must meet these checks:

| Check | Need | Meaning |
|---|---|---|
| On command: steady-state error | ≤ 0.5° | The average size of the error $`\theta_{cmd} - \theta`$ is small. |
| Trimmed: pitch rate | ≤ 1°/s | The nose no longer moves up or down. |
| Stable: pitch swing | ≤ 0.5° | The highest θ minus the lowest θ is small: no oscillation and no drift. |

Each check uses the worst value from all the runs.

### If a check fails

1. Read the grader's report. It names the run with the worst value, and the values that the grader chose for that run.
2. Replay that run with `flightlab replay <folder>`. The grader prints the folder at the end of the report.

## Things to try

- Change the airspeed with the wind tunnel slider while your trim controller
  runs. Does the aircraft stay level? (Look at the $`C_m`$ equation: does
  airspeed appear in it?)
- Tilt the air with the flow angle slider. Now what happens, and why? Does
  your controller correct it? (It can't: it doesn't read the sensors,
  which arrive in the `observations` argument of `update`. That's next
  chapter.)

## Questions

1. What trim elevator did you calculate? What did you find by hand?
2. Is the trim elevator positive or negative? Which way does the elevator
   trailing edge point?
3. Your controller is **open loop**: it never checks what the aircraft is doing.
   What could go wrong with an open-loop controller on a real aircraft?
4. At higher airspeed, does the aircraft swing faster or slower after a gust?
   Why? (Look at $`\bar{q}`$.)
