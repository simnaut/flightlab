# 1.00 — Meet the harness

## What's new

Everything is new. In Part I of the course (chapters 1.00 to 1.18), the
aircraft sits on a **test stand in a wind tunnel**. It is pinned at its center of gravity (CG) and can only **pitch**:
rotate nose-up or nose-down. The air blows past it at a constant 55 m/s. The
only control surface that matters is the **elevator**, the hinged flap at the
back of the horizontal tail.

In the next chapters, you write a **controller**: the code that reads the
aircraft's sensors and decides how to move the elevator. You write no code in
this chapter. The goal is to learn how the aircraft moves before you control
it.

## Observe

1. **Open loop.** No controller, elevator held at zero:

   ```
   flightlab run 1.00 --open-loop
   ```

   The viewer opens in your web browser. If it doesn't, click the link printed
   in the terminal. When you're done, press **Ctrl+C** in the terminal: that
   ends the run and saves it, so `flightlab replay latest` can show it again.
   Closing the browser tab doesn't stop anything; reload the page to get back.

   The aircraft starts 10° nose-up. Watch it swing down, overshoot (swing past
   the angle where it ends up), and settle.
   How many swings before it stops? Where does it settle? (Not at 0°!) Press
   **Reset** to watch it again.

2. **Fly it by hand.**

   ```
   flightlab run 1.00 --manual
   ```

   Use the slider or the arrow keys. The keys work like a pilot's control stick:
   ↓ pulls the stick back, which raises the nose. ↑ pushes the stick forward,
   which lowers the nose.
   Try to hold the nose exactly level (pitch angle θ = 0). Watch the orange elevator at the
   tail: small moves are drawn enlarged so you can see them, while the plot and
   the readout show the true angle.

The viewer starts simple: the aircraft, a pitch plot, an elevator plot, and a
few buttons. More appears as the chapters need it.

## Why it behaves this way

The runs above follow from one equation. The stand removes every motion except pitch, so the whole **plant** (the
system that your controller controls) is one equation: rotational acceleration = pitching moment ÷ moment of inertia.
A **moment** is a turning force (a torque). A dot over a symbol means its rate
of change with time, so $`\dot{q}`$ is the rate of change of the pitch rate.

```math
I_{yy}\,\dot{q} = \bar{q}\,S\,\bar{c}\;C_m, \qquad \dot{\theta} = q
```

| Symbol | Meaning |
|---|---|
| $`\theta`$ | pitch angle: nose above the horizon (rad) |
| $`q`$ | pitch rate (rad/s) |
| $`I_{yy}`$ | moment of inertia about the pitch axis (kg m²) |
| $`\bar{q} = \tfrac{1}{2}\rho V^2`$ | dynamic pressure (Pa) |
| $`\rho`$ | air density (kg/m³) |
| $`S,\ \bar{c}`$ | wing area (m²) and mean chord (m) |
| $`C_m`$ | pitching-moment coefficient (dimensionless) |
| $`\alpha`$ | angle of attack: the angle between the wing and the air (rad) |
| $`\delta_e`$ | elevator angle: trailing edge (the rear edge) down is positive (rad) |
| $`V`$ | airspeed (m/s) |

The dynamic pressure $`\bar{q}`$ and the pitch rate $`q`$ are different
quantities with similar symbols.

The pitching-moment coefficient is built from **stability derivatives**. Each
stability derivative tells how much $`C_m`$ changes when one quantity changes:

```math
C_m = C_{m_0} + C_{m_\alpha}\,\alpha + C_{m_q}\,\frac{q\,\bar{c}}{2V} + C_{m_{\delta_e}}\,\delta_e
```

The term $`q\bar{c}/(2V)`$ is the pitch rate made dimensionless.

- $`C_{m_\alpha} < 0`$: **static stability.** If the nose goes up, the angle of
  attack $`\alpha`$ goes up, and the tail pushes the nose back down. A
  weathervane turns into the wind in the same way.
- $`C_{m_q} < 0`$: **pitch damping.** Rotating makes the tail swing through the
  air, which resists the rotation.
- $`C_{m_{\delta_e}} < 0`$: **elevator power.** Positive elevator (trailing
  edge down) pushes the tail up, which pitches the **nose down**.
- $`C_{m_0}`$: the moment at zero α and zero elevator. Here it's slightly
  nose-up.

On the stand the air is horizontal, so **α = θ**, at least until you tilt the
air (next chapter).

Find these in `flightlab/models/aero.py` and the numbers in
`aircraft/trainer.yaml`. For more background, read chapter 4 of R. W. Beard and
T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*, or the section on
"longitudinal static stability" in any flight dynamics text.

## Your task

Explore the aircraft with the two runs in Observe. Then look at
`student/ch01_00.py`, the template for your controllers. When you are ready,
go to chapter 1.01.

## Questions

Write short answers in `student/notes.md`. The questions of every chapter go
in this file.

1. With the elevator at zero, the aircraft settled at about +3.7°. Use the
   $`C_m`$ equation to explain why. (Hint: what is $`C_m`$ when it stops moving?)
2. Released at 10°, the aircraft oscillates and then stops. Which derivative
   makes it come back, and which makes it stop swinging?
3. When you held the nose level by hand, what elevator angle did you use?
