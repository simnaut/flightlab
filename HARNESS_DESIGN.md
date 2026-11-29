# FlightLab — Harness Design

A progressive flight-control training harness. The student writes one function —
a controller — and the harness supplies the aircraft, the physics, the
visualization, the scenarios, and the grading. Each chapter adds exactly one new
real-world problem the controller must cope with.

The journey starts with an airplane pinned on a wind-tunnel stand that can only
pitch, and ends with a full 6DOF aircraft taking off from one airport, flying a
route, and landing at another.

---

## 1. Goals and non-goals

**Goals**

- **Very gradual difficulty.** One new concept per chapter. A student should
  rarely have to change more than ~20 lines of their controller between chapters.
- **See the physics.** Real-time visualization of the aircraft, its control
  surfaces, and rolling time-history plots, so cause and effect are visible.
- **Real aerospace vocabulary.** The plant is built from standard stability
  derivatives ($`C_{m_\alpha}`$, $`C_{m_q}`$, $`C_{m_{\delta_e}}`$, $`C_{l_p}`$, $`C_{n_\beta}`$, …) so what the student reads in a
  flight-dynamics textbook maps directly to the code and the sim.
- **One plant, many rigs.** A single 6DOF simulation engine is built up front.
  Early chapters *constrain* it (lock degrees of freedom) rather than using a
  separate toy model. Nothing the student learns is invalidated later.
- **Objective feedback.** Every chapter has headless, seeded, repeatable pass
  criteria (settling time, overshoot, tracking error, touchdown sink rate…).
- **Classical control is the path.** P → PD → PID → cascaded loops → guidance.

**Non-goals**

- Not a game or a high-fidelity commercial sim. Flat, non-rotating earth; one
  generic aircraft; simple engine.
- Modern methods (state-space, LQR, Kalman filters, MPC) are **not required** by
  any chapter. The harness is designed so they *can* be used (see §10).

---

## 2. Big picture

```mermaid
flowchart LR
    subgraph harness["flightlab harness (Python)"]
        CFG["Chapter config<br/>chapter.yaml"] --> SCN["Scenario<br/>refs · winds · faults"]
        SCN --> SIM["Simulation loop"]
        SIM --> LOG["Logger"]
        LOG --> GRD["Grader"]
        LOG --> SRV["Viz server<br/>live or replay"]
    end
    SIM -- observations --> CTL["student/chNN_MM.py<br/>Controller.update()<br/><i>the only file the student edits</i>"]
    CTL -- Command --> SIM
    SRV -- "telemetry frames" --> WEB["Browser client"]
    WEB -- "interactive inputs" --> SRV
    style CTL stroke-width:3px
```

The simulation loop runs several fixed rates on sim time:

```mermaid
sequenceDiagram
    participant P as Physics (200 Hz)
    participant S as Sensors (per-sensor rate)
    participant C as Controller (default 50 Hz)
    participant V as Viz (~30 fps)
    loop every 5 ms of sim time
        P->>P: RK4 step of the 6DOF plant + ground contact
        P->>S: true state
    end
    loop every 20 ms of sim time (lowered in some chapters)
        S->>C: observations
        C->>P: Command (held until the next tick)
    end
    loop every ~33 ms of wall-clock
        P-->>V: telemetry frame
    end
```

Sim time is authoritative. In live runs, the Python side paces the sim against
the wall clock up to the selected playback speed (0.25×, 1×, 4×…) and the
browser only displays it; headless runs go as fast as the CPU allows.

### 2.1 Technology choices

**Everything the student touches is Python**: the controller, the sim, the
grader, and the viz server. **The viz client runs in the web browser.**

- **One language for the student.** He can read the plant he's controlling
  (e.g., `models/aero.py` is the Cm equation from his textbook), set
  breakpoints across the controller/sim boundary, and modify the physics to
  experiment. A compiled sim would be a black box behind a build system. The
  browser client is presentation only: no physics, no control logic, nothing
  that changes a run's result.
- **Speed is adequate.** A numpy 6DOF RK4 step costs about 0.8 ms (measured
  on the M1 pitch rig), so the sim runs about 3× faster than real time:
  plenty for live viewing at 1×, and the viewer says when a faster playback
  speed can't be reached. If headless grading over many seeds gets slow,
  `numba` on the dynamics function can be added later without changing any
  interfaces.
- **Viz in the browser.** `flightlab run` starts a local server and opens the
  viewer in the student's browser (§5.1). Nothing to install beyond Python
  packages, it works the same on Linux, macOS, Windows and WSL, it can be
  watched from another device, and Parts V–VI get a proper 3D renderer
  (three.js).
- **No build step for students.** The client is plain HTML, CSS and ES modules
  with vendored libraries (Preact + htm + signals for the UI, uPlot for plots),
  shipped inside the Python package. Students never install Node or run a
  bundler.
- **Setup:** managed with `uv` (`uv sync`, then `uv run flightlab run 1.00`) so
  there's no virtualenv or dependency wrangling for a beginner.

---

## 3. Student-facing interface

### 3.1 The controller

```python
# student/ch01_03.py
from flightlab import ControllerBase, Command

class Controller(ControllerBase):
    def reset(self, info):
        """Called once before each run.
        info: aircraft limits, controller rate, nominal model, chapter metadata."""
        self.integral = 0.0

    def update(self, observations, dt) -> Command:
        """Called at the controller rate. Return surface/throttle commands."""
        err = observations.ref.theta - observations.sensors.theta
        self.log("pitch_err", err)            # appears in live plots + logs
        return Command(elevator=-2.0 * err)
```

- **`observations`** grows chapter by chapter. Fields that don't exist yet in a chapter
  are simply absent, which makes the chapter's scope explicit.
  - `observations.t` — sim time
  - `observations.ref` — what the harness is asking for (θ_cmd, altitude_cmd, flight plan…)
  - `observations.sensors` — what the aircraft can measure (perfect early, noisy later)
  - `observations.truth` — true state; present in early chapters only (see §7)
- **`Command`** fields: `elevator`, `aileron`, `rudder` (radians, surface
  deflection), `throttle` (0–1), `brake` (0–1). Unused fields are ignored by the
  chapter. Commands outside limits are clipped by the actuator model, not
  rejected — saturation is part of the lesson.
- **`self.log(name, value)`** — student telemetry. Any logged signal can be added
  to the live plot panel and is saved with the run. This is the main debugging
  tool and should be encouraged from chapter 1.

### 3.2 One file per chapter

The student keeps a file per chapter (`student/ch01_03.py`, …).
`flightlab new 1.04` copies the previous chapter's file as the starting point.
This keeps a history of their progress, makes regressions easy to diagnose, and
lets them compare old vs new controllers on the same scenario. From Part II on,
they're encouraged to factor reusable pieces (their own `PID` class, filters)
into `student/lib/`.

### 3.3 CLI

```
flightlab list                      # chapters, status (passed / not yet)
flightlab guide 1.03                # print the chapter's guide
flightlab run 1.03                  # live viz with student controller
flightlab run 1.03 --manual         # fly it yourself (sliders / keyboard)
flightlab run 1.03 --open-loop      # no controller, surfaces neutral (finding trim is 1.01's job)
flightlab grade 1.03                # headless, N seeded scenarios → report
flightlab replay runs/<run-id>      # replay a saved run in the viz
flightlab compare runs/<a> runs/<b> # overlay two runs' plots (planned, M2)
flightlab new 1.04                  # start next chapter from your 1.03 file
```

---

## 4. Plant (the simulation)

### 4.1 Conventions (documented loudly — students trip on these)

- World frame: **NED** (north-east-down), flat, non-rotating earth.
- Body frame: **FRD** (x forward, y right wing, z down), origin at the CG.
- Angles: radians internally; the viz and plots can show degrees.
- Attitude state: quaternion (no gimbal lock); Euler angles (φ, θ, ψ) are
  provided in `observations`.
- Surface sign conventions (standard): positive elevator = trailing edge down =
  nose-down moment ($`C_{m_{\delta_e}} < 0`$); positive aileron = right roll; positive rudder =
  trailing edge left = nose-left ($`C_{n_{\delta_r}} < 0`$).

### 4.2 State vector

```math
x = \big[\;
\underbrace{p_N,\, p_E,\, p_D}_{\text{position (m, NED)}},\;
\underbrace{u,\, v,\, w}_{\text{body velocity (m/s)}},\;
\underbrace{q_0,\, q_1,\, q_2,\, q_3}_{\text{attitude quaternion}},\;
\underbrace{p,\, q,\, r}_{\text{body rates (rad/s)}},\;
\underbrace{\delta_e,\, \delta_a,\, \delta_r}_{\text{actual surfaces}},\;
\underbrace{n}_{\text{engine}},\;
\underbrace{m_{fuel}}_{\text{kg}}
\;\big]^T
```

Note the two different q's: $`q`$ is pitch rate, while $`q_0 \ldots q_3`$ are
quaternion components (and $`\bar{q}`$ is dynamic pressure). In code these are
`q`, `quat`, and `qbar` to avoid confusion.

The order is fixed and documented, and exposed as named indices
(`flightlab.state.IDX.q`), so a student can build models against it later.

### 4.3 Dynamics core

- Standard rigid-body 6DOF equations (forces and moments in body axes),
  integrated with fixed-step RK4 at 200 Hz.
- Implemented as a **pure function** with no hidden state:

  ```math
  \dot{x} = f(x,\, u,\, \text{params},\, \text{env})
  ```

  Everything with memory (actuators, engine lag, fuel, sensor delay
  buffers) lives in explicit state. This is required for rigs, trimming,
  linearization, and replay (§10).
- Ground contact is computed inside `f` as a force/moment contribution (§4.8).

### 4.4 Rigs (DOF constraints)

Early chapters use a virtual **test rig** that locks degrees of freedom. The
same `f` is evaluated; the rig then zeros the derivatives of locked states and
prescribes the air-relative velocity.

| Rig | Free states | Air-relative velocity | Used in |
|---|---|---|---|
| `pitch_gimbal` | θ, q | prescribed (tunnel airspeed + gusts) | Part I |
| `roll_gimbal` | φ, p | prescribed | Part II |
| `attitude_gimbal` | φ, θ, ψ, p, q, r | prescribed | Part III |
| `heave_pitch` | θ, q, altitude, vertical speed (forward speed held) | from motion + wind | Part IV (start) |
| `longitudinal` | x, z, u, w, θ, q | from motion + wind | Part IV |
| `free` | everything | from motion + wind | Parts V–VI |

The gimbal pivot is always at the CG (gravity produces no torque on the rig).
When the CG moves in later chapters, it moves *relative to the aerodynamic
center*, which is what changes stability.

### 4.5 Aircraft

A generic high-wing light trainer with tricycle gear (≈1000 kg, stall ≈ 25 m/s,
cruise ≈ 55 m/s), with parameters derived from public textbook data. Recommended
references (the student should use one of these as a companion text):

- Beard & McLain, *Small Unmanned Aircraft: Theory and Practice* — builds the
  same 6DOF model chapter by chapter, with an autopilot design that closely
  matches this harness's progression.
- Stevens, Lewis & Johnson, *Aircraft Control and Simulation*.
- Roskam, *Airplane Flight Dynamics and Automatic Flight Controls*.

Parameters live in `aircraft/trainer.yaml`: geometry (S, b, c̄), mass and
inertia (dry), fuel tank location and capacity, aero derivatives, actuator
limits, engine data, gear geometry.

### 4.6 Aerodynamics

Coefficient build-up in stability/body axes:

```math
\begin{aligned}
C_L &= C_{L_0} + C_{L_\alpha}\,\alpha + C_{L_q}\,\frac{q\bar{c}}{2V} + C_{L_{\delta_e}}\,\delta_e \\
C_D &= C_{D_0} + K\,C_L^2 \qquad \text{(drag polar)} \\
C_m &= C_{m_0} + C_{m_\alpha}\,\alpha + C_{m_q}\,\frac{q\bar{c}}{2V} + C_{m_{\delta_e}}\,\delta_e \\
C_Y &= C_{Y_\beta}\,\beta + C_{Y_p}\,\frac{pb}{2V} + C_{Y_r}\,\frac{rb}{2V} + C_{Y_{\delta_r}}\,\delta_r \\
C_l &= C_{l_\beta}\,\beta + C_{l_p}\,\frac{pb}{2V} + C_{l_r}\,\frac{rb}{2V} + C_{l_{\delta_a}}\,\delta_a + C_{l_{\delta_r}}\,\delta_r \\
C_n &= C_{n_\beta}\,\beta + C_{n_p}\,\frac{pb}{2V} + C_{n_r}\,\frac{rb}{2V} + C_{n_{\delta_a}}\,\delta_a + C_{n_{\delta_r}}\,\delta_r
\end{aligned}
```

Coefficients become forces and moments through dynamic pressure
$`\bar{q} = \tfrac{1}{2}\rho V^2`$:

```math
L = \bar{q} S C_L, \quad D = \bar{q} S C_D, \quad Y = \bar{q} S C_Y, \qquad
\mathcal{L} = \bar{q} S b\, C_l, \quad M = \bar{q} S \bar{c}\, C_m, \quad N = \bar{q} S b\, C_n
```

On the `pitch_gimbal` rig (Part I) the whole plant reduces to one equation,
which is the first thing the student will read in the code:

```math
I_{yy}\,\dot{q} = \bar{q}\,S\,\bar{c}\left(C_{m_0} + C_{m_\alpha}\,\alpha + C_{m_q}\,\frac{q\bar{c}}{2V} + C_{m_{\delta_e}}\,\delta_e\right), \qquad \dot{\theta} = q
```

- **CG effect:** moments are computed about the aerodynamic reference point and
  transferred to the actual CG, so moving the CG changes the effective
  $`C_{m_\alpha}`$ (static margin) physically, not by editing a number.
- **Stall:** smooth sigmoid blending between linear and flat-plate models
  (Beard & McLain style). Off by default until it's a chapter topic; smooth so
  the model stays differentiable.
- **Ground effect:** simple CL increase / induced-drag reduction below one
  wingspan. Enabled in the landing chapters.

### 4.7 Propulsion, mass, atmosphere

- **Engine/propeller:** first-order spool lag on engine state $`n`$ toward the
  throttle command $`\delta_t`$, and a simple thrust model:

  ```math
  T = T_{max}(\rho)\, n \left(1 - \frac{V}{V_{max}}\right), \qquad \dot{n} = \frac{\delta_t - n}{\tau_{eng}}
  ```

  Thrust line can be offset from the CG (pitch-with-power coupling),
  enabled when power is introduced. P-factor and torque are optional extras.
- **Fuel:** flow ∝ throttle. CG and inertia are recomputed from dry mass + tank
  contents every step.
- **Atmosphere:** ISA density vs altitude. Constant in the gimbal chapters.

### 4.8 Ground and airports

- Three gear contact points (nose + two mains), each a spring-damper normal force
  with rolling friction, brakes on the mains, and nosewheel steering linked to
  rudder.
- Runways: a heading, threshold position, length (≈1200 m), width (30 m), and
  elevation. Airport B is ~15 km from airport A and at a different elevation.
- **Failure detection:** hard landing (sink rate limit), tail strike, nose-gear
  first, wingtip strike, departing the runway, overspeed, stall below a safe
  altitude. A failure ends the run with a clear message in the viz.

### 4.9 Environment / disturbances (all switchable by chapter config)

- Steady wind vector (any direction, can vary with altitude for shear).
- Discrete gusts: step and "1 − cosine" shapes, vertical/longitudinal/lateral.
- Continuous turbulence: Dryden model, intensity levels (light/moderate).
- Tunnel airspeed profile (gimbal rigs): constant, steps, slow sinusoid.
- Live air-vector override (stand rigs only, see §5.5): an offset the student
  sets from the viz, added on top of the scenario's scripted air vector.
- Parameter uncertainty: the true plant differs from the yaml by physical
  causes (tail efficiency, CG shift, single coefficients), drawn per seeded
  grading scenario (§8), so tuning against one run isn't enough.
- Scripted gusts: 1 − cosine bumps in tunnel flow angle (`gusts`, or drawn per
  seed with `randomize.gust`). Scripted kicks: short moment pulses (`kicks`,
  or `randomize.kick`), the Part I disturbance before gusts arrive in 1.12.

### 4.10 Actuators

Per surface: position limits, rate limit, first-order lag (servo bandwidth), and
optional deadband/backlash. Each is turned on in its own chapter. The viz always
shows **commanded vs actual** deflection.

### 4.11 Sensors

Three levels, selected by chapter:

1. **Truth:** perfect state.
2. **Navigation solution (default for most of the course):** what an
   autopilot's AHRS/INS + air-data computer would output: attitude, rates,
   airspeed, altitude, vertical speed, position, ground speed, track — each with
   configurable noise, bias, sample rate, and latency.
3. **Raw sensors (optional, for the curious):** accelerometers, gyros,
   magnetometer, GPS, barometer, pitot. Never required by a chapter; supports
   writing your own estimator (§10).

Noise and bias statistics are published in `info.sensors` (not hidden).

---

## 5. Visualization

A **browser client** served by the Python process that runs the sim. Python owns
the simulation and its clock; the browser draws what it is sent and sends back
what the student does. The same client serves live runs and replays.

### 5.1 Architecture

```mermaid
flowchart LR
    subgraph proc["flightlab run: one Python process"]
        subgraph simt["Sim thread"]
            Q["Input queue"] -- "applied between physics steps" --> SIM["Simulation<br/>owns the clock"]
            SIM -- "appends rows, 100 Hz" --> LOG["RunLog"]
        end
        subgraph iot["asyncio thread"]
            SRV["websockets server<br/>localhost by default"]
        end
        SRV -- "enqueues inputs" --> Q
        LOG -- "new rows, ~30 Hz" --> SRV
    end
    SRV -- "hello · frame (JSON)" --> WEB["Browser client<br/>static ES modules"]
    WEB -- "kick · set_air · pause · step" --> SRV
```

#### Process model

- `flightlab run 1.03` (and `replay`) starts one Python process. It serves the
  viewer on `127.0.0.1` on a free port, prints the URL, and opens it with
  `webbrowser`. If no browser opens (common on WSL, or on a headless machine),
  the student clicks the printed URL. **Ctrl+C** in the terminal ends the run
  and saves the log for `flightlab replay latest`. Closing the tab doesn't stop
  anything, and a reload reconnects.
- **Other devices.** `--host <address>` serves on another interface, e.g. the
  machine's Tailscale IP, to watch from a tablet; `--port` fixes the port so
  the address stays the same between runs. The default stays localhost-only.
- **Sim thread** (`viz/runner.py`). Wakes at 60 Hz, applies queued inputs, and
  advances the sim by `elapsed wall time × speed` unless paused. Pause,
  single-step (one controller period), playback speed and reset are Python
  state, not client state.
  - The sim moves in whole 5 ms physics steps, so each tick lands up to one
    step past its target. The next tick aims from the *intended* sim time,
    not from where the sim landed, so 1× stays at real time instead of
    drifting fast.
  - It measures the speed it actually achieves. If the sim can't keep up with
    the selected speed, the status bar says so.
- **Server thread** (`viz/server.py`). An asyncio event loop running the
  `websockets` library. It serves the static client files over HTTP and the
  WebSocket at `/ws` on the same port. About 30 times a second it sends each
  connected browser the log rows recorded since that browser's last frame.
- **Locking.** The server reads the log under a lock. The sim thread holds it
  for slices of at most ~8 ms of physics steps and then yields, so a reader
  always gets a turn even when the sim is running flat out.
- **Breakpoints.** If the student stops at a breakpoint in their controller,
  only the sim thread blocks. The server keeps sending frames, marked *busy*
  after 0.5 s, and the page shows "Waiting for your code" instead of
  disconnecting.
- **Inputs go through a queue.** The server never calls into `Simulation`
  directly. Inputs are queued and the sim thread applies them between physics
  steps, then logs them as timestamped events (§5.6). Every input lands at a
  definite sim time, so replays stay exact.
- **Errors.** A `ControllerError` or `SimulationError` pauses the run. The
  browser shows the message and the student's traceback, which is also printed
  in the terminal. Play is disabled until Reset.

#### Protocol

JSON messages over one WebSocket, each with a `type` field. Rows arrive at
the 100 Hz log rate with a few dozen channels, about 40 KiB/s at 1×, so JSON
is fine. Binary `Float64Array` frames are an optimization to add only if a
later Part needs it. NaN values are sent as `null`.

**Server → browser**

| `type` | When | Contents |
|---|---|---|
| `hello` | on connect | protocol version, chapter (id, title, rig, duration), mode (`controller` / `manual` / `open_loop` / `replay`), `live`, controller period, tunnel defaults and slider ranges, manual elevator range, unlocked viewer `features` (§5.3); for replays, the run's duration |
| `frame` | ~30 Hz | `state`: sim time, run state (`running` / `paused` / `finished` / `error`), selected and achieved speed, `busy`, reset `generation`, the error (message + student traceback) if any, and, for live runs, manual mode, manual elevator and the wind tunnel target. `rows`: new log rows in columnar form (`{"t": [...], "theta": [...], "log.error_deg": [...]}`), without the raw `x.*` state-vector channels. `reset: true` means "clear and start over" |

A browser that connects (or reconnects, or connects after a reset) gets a
`reset` frame with the last 30 s of log first. Student `self.log()` channels
are just more `log.*` columns, so the signal picker finds new ones as they
appear. On connect and after a reset the browser takes its control values
(manual mode, elevator, air target) from `state`. Otherwise its controls stay
authoritative.

**Browser → server**

| `type` | Fields | Maps to |
|---|---|---|
| `pause` / `resume` / `step` | — | sim-thread clock (`step` pauses, then advances one controller period) |
| `speed` | `value` (0.05–16) | playback speed |
| `reset` | — | saves the run so far, then `Simulation.reset()`; manual mode and elevator carry over |
| `kick` | `sign` | `Simulation.kick()` |
| `set_air` | `airspeed` (m/s), `flow_angle` (rad), `smooth` | `Simulation.set_air()` |
| `reset_air` | `smooth` | `Simulation.reset_air()` |
| `manual` | `enabled` | `Simulation.set_manual()` |
| `elevator` | `value` (rad) | `Simulation.set_manual_elevator()` |

Malformed or unknown messages are ignored. In replay mode only the clock
messages (pause, resume, step, speed, reset) apply. Planned with later
milestones: `seek` for replays, `overlay` (a previous run's traces faded
behind the live ones, §5.5), and new inputs per Part (`gust`, `aileron`,
`rudder`, `throttle`, lateral flow) alongside the `Simulation` methods they
call.

**Security.** By default the server listens on localhost only. The URL
carries a random per-run token that the WebSocket handshake must present
(compared in constant time). Any web page can try to open a WebSocket to
localhost, so without the token another site could drive the student's run.
Static files need no token, since they're the same for everyone. With
`--host`, anyone who can reach that address can load the page, but only
someone with the printed link can connect to the run.

#### Client

- **No build step.** `flightlab/viz/web/` holds `index.html`, `app.css` and
  ES modules loaded directly by the browser. An import map in `index.html`
  maps bare names (`preact`, `uplot`, …) to vendored single files in
  `web/vendor/`, whose `README.md` lists each library's version, source file
  and license. They're shipped as package data. Nothing is fetched from a CDN,
  so the viewer works offline. Updating a library means replacing one file;
  nobody needs Node.
- **UI framework:** [Preact](https://preactjs.com) with
  [htm](https://github.com/developit/htm) (tagged templates instead of JSX, so
  no compiler) and [@preact/signals](https://github.com/preactjs/signals).
  Preact renders the layout and every control. Signals hold connection,
  run state, control values and the signal list, so a change re-renders only
  what reads it. About 25 KB in all.
- **Drawing stays outside Preact.** The side view and the plots are plain
  classes that Preact mounts once. A `requestAnimationFrame` loop redraws them
  from the telemetry store (`js/store.js`, the last 60 s of rows) only when a
  new frame has arrived. This keeps 30 fps cheap, and it's the pattern the
  three.js view will use too.
- **Plots:** [uPlot](https://github.com/leeoniya/uPlot), rolling 20 s window.
  Flat traces get at least a ±1 y-range, instead of uPlot's default 0–100.
- **Aircraft views:** SVG. The side view (`js/side_view.js`) draws in world
  meters inside a `scale(1,-1)` group, so the geometry and rotation signs match
  the physics (x forward, y up, positive rotation = nose up). The air arrow's
  handle is dragged with pointer events, so it works with a mouse or touch. On
  touch screens (`any-pointer: coarse`) the handle is drawn about twice as big,
  with a larger invisible grab area, and the view ignores browser panning and
  zooming while you drag.
  three.js comes in for the optional 3D chase view (M6).
- **Keyboard:** ↑/↓ move the elevator by 0.5° and switch to manual, Space
  centers it, P pauses.
- **Files:** `main.js` (signals, components, render loop), `connection.js`
  (WebSocket with reconnect), `store.js`, `side_view.js`, `plots.js`,
  `theme.js` (shared colors).
- **Screenshots for chapter guides:** the hidden `--screenshot PATH --until T
  [--kick-at T]` options advance the sim headless, then capture the page with
  Playwright's headless Chromium. Playwright is in the optional `browser`
  extra, so students don't install it.

### 5.2 Layout

The full layout, once every Part I element is unlocked (§5.3):

```
┌──────────────────────────────┬───────────────────────────────┐
│                              │  θ_cmd, α, θ        (rolling) │
│   Aircraft view(s)           ├───────────────────────────────┤
│   (depends on Part)          │  q                            │
│                              ├───────────────────────────────┤
│                              │  δe (cmd vs actual later)     │
│                              ├───────────────────────────────┤
│                              │  tunnel airspeed, flow angle  │
├──────────────────────────────┼───────────────────────────────┤
│ ▶ ❚❚ ⏭ step  speed 1×  reset │  student self.log() signals   │
│ [kick] [gust] [manual] [air] │  (selectable)                 │
└──────────────────────────────┴───────────────────────────────┘
```

### 5.3 What appears when

The viewer shows only what the current chapter needs, so a beginner isn't
facing every plot and control on day one. Each chapter's `chapter.yaml` lists
the viewer elements it **unlocks**. The viewer shows everything unlocked by
that chapter and all earlier ones, so elements appear as the course reaches
them and then stay:

```yaml
viewer:
  unlock: [theta_cmd, sim_step]
```

The known names live in `VIEWER_FEATURES` (`flightlab/scenario/chapter.py`),
and a typo fails chapter loading. The server sends the resolved list in
`hello.features`.

| Chapter | Unlocks | Why there |
|---|---|---|
| always | aircraft side view, pitch and elevator plots, Play/Pause, Reset | the minimum to watch the aircraft |
| 1.00 | `manual` | the guide flies it by hand |
| 1.01 | `tunnel`: wind tunnel panel, air arrow, α (side view, readout, pitch plot), tunnel plot | first tunnel exercises (airspeed vs swing rate, α = θ + flow angle) |
| 1.02 | `theta_cmd` (command trace and readout), `sim_step` (Step button, playback speed), `kick` | the command starts changing; the guide slows replays down; with feedback, a kick shows the controller fighting back (before that, the open-loop release at 10° already shows the swing) |
| 1.03 | `pitch_rate` (q plot and readout) | D control feeds back q |
| 1.07–1.08 (planned) | `elevator_cmd` (cmd vs actual trace, ghost surface) | rate limits and servo lag make them differ |

Two things don't need unlocking: the **Your signals** plot and picker appear as
soon as the controller calls `self.log()`, and `--manual` always shows the
manual controls. A chapter guide that unlocks something says so in a short
**New in the viewer** line under "What's new".

### 5.4 Views by Part

| Part | Aircraft views |
|---|---|
| I (pitch rig) | Side view on stand: wind arrows (length ∝ airspeed, tilt = gust), velocity vector, α arc, elevator with small deflections drawn enlarged (about ×3 near zero, fading to true size near the limit) |
| II (roll rig) | Rear view: bank angle, aileron deflection |
| III (attitude rig) | Side + rear + top views, attitude indicator |
| IV (longitudinal) | Scrolling side view with terrain line, altitude and speed tapes |
| V–VI (free) | Top-down map (route, runways, ground track), vertical profile (altitude vs distance, glidepath), primary flight display, optional 3D chase camera (three.js) |

### 5.5 Interactive tools

- **Pause / single-step / playback speed.**
- **Kick:** applies a moment impulse about the free axis. This is the quickest
  way to *feel* stability, damping, and disturbance rejection.
- **Gust button:** fires a discrete gust on demand.
- **Manual mode:** slider/keyboard control of the surfaces, so the student can
  try flying it by hand before automating it. Doing this at the start of a Part
  is part of the chapter guide.
- **Overlay reference run** (planned, M2): show a previous run's traces faded
  behind the live ones.

#### Wind tunnel panel (stand chapters, Parts I–III)

While the aircraft is on a stand, the student can change the air flowing over it
in real time and watch their controller respond.

- **Controls:**
  - **Airspeed** slider (e.g., 15–70 m/s). Changes dynamic pressure, so control
    power and stiffness change with it.
  - **Vertical flow angle** (up/down-flow, e.g., ±15°). Changes α without
    changing θ, which is exactly what a vertical gust does.
  - **Lateral flow angle** (Part II–III, e.g., ±15°). Creates sideslip β, which
    rolls the aircraft through dihedral effect ($`C_{l_\beta}`$) and yaws it
    through weathercock stability ($`C_{n_\beta}`$).
  - **Turbulence** intensity slider (off / light / moderate).
  - **Reset air** returns to the chapter's scripted air vector.
- **Direct manipulation:** the air arrows in the side (and, from Part III,
  top/rear) views can be dragged. Arrow length = airspeed, tilt = flow angle.
- **Sudden vs smooth:** a toggle chooses whether changes apply instantly (like a
  sharp-edged gust) or ramp in over about a second. It is called *Sudden*, not
  *Step*, because **Step** is the button that advances one controller update.
- **Cause and effect in the plots:** airspeed and flow angles get their own
  plot traces, so the student sees "I tilted the air" on the same time axis as
  "α jumped, θ dipped, the elevator moved, θ recovered".
- **Available from chapter 1.01** (1.00 keeps the viewer minimal), ahead of
  the gust and airspeed chapters. It makes the "Observe first" step hands-on:
  before 1.12, the student can tilt the air and *see* their PID fail to reject
  it. Chapter guides list specific experiments under "Things to try".
- **What the controller sees:** the air vector is a disturbance, not an
  observation. The controller only learns about it through its effect on the
  aircraft, plus airspeed once the airspeed sensor arrives (1.14), just like a
  real aircraft.
- **Free-flight chapters** (Parts IV–VI) keep the gust button but not this
  panel; there, wind comes from the scenario.

### 5.6 Logging and replay

Every graded run, and every live run when it ends (Ctrl+C) or is reset after
more than 1 s, writes `runs/<timestamp>_<chapter>_<label>/` with full state, commands,
sensors, student telemetry (`.npz`/CSV), the resolved config, and the seed.
Interactive inputs (wind tunnel panel, kicks, gust button, manual surface
commands) are logged as timestamped events, so a replay reproduces the run
exactly. Runs with interactive inputs are marked *sandbox*; grading always
uses the scripted, headless scenarios.
Replay uses the same browser client, fed from the saved log instead of a live sim. Logs can also be loaded in a notebook for analysis.

---

## 6. Chapters

Each chapter is a folder:

```
chapters/1.03_integral/
  chapter.yaml     # rig, enabled effects, observations fields, scenarios, pass criteria,
                   # viewer elements unlocked (§5.3)
  GUIDE.md         # concept, physics you need, your task, things to try, questions
```

`GUIDE.md` structure, every chapter:
1. **What's new** — the one thing that changed, and why real aircraft have it.
2. **Physics you need** — short, with textbook pointers.
3. **Observe first** — run your previous controller on this chapter and describe
   what goes wrong (this is the hook for every chapter).
4. **Your task** — what to implement.
5. **Pass criteria** — the numbers the grader checks.
6. **Things to try** — experiments (kick it, change a gain ×2, turn the effect off).
7. **Questions** — short conceptual questions to answer in a notes file.

Pass criteria below are indicative; exact thresholds are set by running the
instructor reference solutions (§9).

The six Parts, and how the aircraft is freed up along the way:

```mermaid
flowchart LR
    P1["<b>Part I</b><br/>Pitch stand<br/>1 DOF: θ"] --> P2["<b>Part II</b><br/>Roll stand<br/>1 DOF: φ"]
    P2 --> P3["<b>Part III</b><br/>3-axis stand<br/>rotations only"]
    P3 --> P4["<b>Part IV</b><br/>Longitudinal flight<br/>x, z, θ"]
    P4 --> P5["<b>Part V</b><br/>Free flight<br/>6 DOF"]
    P5 --> P6["<b>Part VI</b><br/>Airport A to B<br/>6 DOF + ground"]
```

### Part I — Pitch on a gimbal (1DOF: θ)

Wind-tunnel stand, constant airspeed, pivot at the CG. Only the elevator matters.

| # | New concept | Student does | Graded on |
|---|---|---|---|
| 1.00 | Meet the harness | Run open loop and watch it settle; fly by hand in manual mode | — (orientation) |
| 1.01 | Trim | Return a constant elevator that holds θ = 0 (found by experiment and by calculation) | On command ≤ 0.5°, trimmed, stable |
| 1.02 | Proportional control | $`\delta_e = -K_p(\theta_{cmd} - \theta)`$; observe steady-state error from $`C_{m_0}`$ and oscillation at high gain | On command ≤ 1.5°, overshoot ≤ 60 % |
| 1.03 | Derivative / damping | Add rate feedback using q; see overshoot vanish | Overshoot ≤ 10 %, settling ≤ 1 s |
| 1.04 | Integral action | PID; steady-state error removed | On command ≤ 0.2° |
| 1.05 | Step and ramp tracking | Command schedule of steps and ramps; tune for a trade-off | RMS error ≤ 0.9°, elevator ≤ 15° |
| 1.06 | Surface limits | Saturation causes integrator windup; implement anti-windup | Recovery from large step without overshoot blowup |
| 1.07 | Rate limits | Elevator can't move instantly; retune | Same as 1.05 under rate limit |
| 1.08 | Servo lag | First-order actuator lag; see phase loss cause oscillation | Stability margin proxy (no sustained oscillation) |
| 1.09 | Discrete time | Controller rate drops to 20 Hz, one-step compute delay | Same as 1.05 at 20 Hz |
| 1.10 | Sensor noise | Noisy θ and q; raw derivative chatters; filter it | Elevator activity (RMS δe rate) below limit |
| 1.11 | Sensor bias | Constant bias on θ; understand what integral can't fix | Explain + pass with bias-aware design |
| 1.12 | Vertical gusts | α ≠ θ in grading for the first time; discrete gusts | Peak θ deviation per gust |
| 1.13 | Turbulence | Continuous Dryden turbulence | RMS θ error |
| 1.14 | Airspeed changes | Tunnel speed varies; control power $`\propto \bar{q}`$; gain scheduling | Consistent response across speeds |
| 1.15 | CG location | CG moves aft toward neutral point; less stable airframe | Pass at 3 CG positions |
| 1.16 | Relaxed stability | CG aft of neutral point; open-loop unstable | Stable at unstable CG (the "fly-by-wire" chapter) |
| 1.17 | Fuel burn | CG and inertia drift during the run | Pass over full fuel range |
| 1.18 | Part I capstone | Everything on, randomized seeds, parameter uncertainty | Pass N of N seeded scenarios |

### Part II — Roll on a gimbal (1DOF: φ)

Short Part: the student reuses their PID class on a new axis. Shows how
transferable the skills are, and introduces their `student/lib/`.

| # | New concept | Student does | Graded on |
|---|---|---|---|
| 2.01 | Roll dynamics | Open loop: roll damping ($`C_{l_p}`$) makes roll rate settle, not angle | — |
| 2.02 | Roll rate control | Aileron → p loop | p tracking |
| 2.03 | Bank angle hold | Outer φ loop around inner p loop — **first cascade** | φ steps, settling |
| 2.04 | Roll with realism | Limits, lag, noise, gusts on together | Part II capstone |

### Part III — Attitude on a 3-axis gimbal (rotations only)

| # | New concept | Student does | Graded on |
|---|---|---|---|
| 3.01 | Three axes at once | Run Part I + II controllers together; yaw is free | — |
| 3.02 | Euler angles and coupling | See how roll changes pitch/yaw rates; φ/θ/ψ vs p/q/r | Hold attitude with cross-axis kicks |
| 3.03 | Adverse yaw | Aileron causes yaw; add aileron→rudder interconnect | Sideslip during roll |
| 3.04 | Dutch roll and yaw damper | Lightly damped yaw/roll oscillation; washout yaw damper | Dutch roll damped within 2 cycles |
| 3.05 | Sideslip hold | Rudder holds β = 0 under lateral gusts | Peak β |
| 3.06 | Attitude capstone | All three axes, disturbances, noise | Pass N seeded scenarios |

### Part IV — Longitudinal flight (released from the stand)

| # | New concept | Student does | Graded on |
|---|---|---|---|
| 4.01 | Heave + pitch rig | Forward speed held; aircraft can rise/fall. Lift ≠ weight → climbs/sinks | — |
| 4.02 | Altitude hold | Cascade: altitude → θ_cmd → their pitch controller | Altitude steps |
| 4.03 | Free longitudinal, open loop | Speed is free: see the **phugoid** (slow speed/altitude exchange) and short period | — |
| 4.04 | Throttle and airspeed | Throttle → airspeed loop | Airspeed steps |
| 4.05 | Coupling | Elevator changes speed, throttle changes altitude; thrust-line offset | Altitude + speed held together |
| 4.06 | Climbs and descents | Track commanded flight-path angle / vertical speed | Profile tracking |
| 4.07 | Stall awareness | Stall model on; protect against low speed / high α | No stall during profile |
| 4.08 | Altitude-varying air | Density changes with altitude; revisit scheduling | Profile at two altitudes |
| 4.09 | Longitudinal capstone | Wind, turbulence, noise, fuel burn | Pass N seeded scenarios |

### Part V — Full 6DOF flight

| # | New concept | Student does | Graded on |
|---|---|---|---|
| 5.01 | Free flight, open loop | Spiral and Dutch roll modes in free flight | — |
| 5.02 | Wings level + altitude/speed hold | Combine Parts III and IV | Hold for 2 min with gusts |
| 5.03 | Coordinated turns | Bank to turn; rudder keeps β ≈ 0; elevator holds altitude in turn | Altitude loss and β in turns |
| 5.04 | Heading hold | Cascade: heading → φ_cmd → bank controller | Heading steps |
| 5.05 | Wind and course | Heading ≠ ground track; track course over ground | Course error in crosswind |
| 5.06 | Straight-line path following | Follow a line between two points (cross-track error) | Cross-track RMS |
| 5.07 | Waypoint navigation | Sequence through a list of waypoints; turn anticipation | Route completion, cross-track |
| 5.08 | 3D path following | Follow waypoints with altitude and speed schedule | 3D tracking error |
| 5.09 | 6DOF capstone | Full route in the air with wind, turbulence, noise | Pass N seeded scenarios |

### Part VI — Airport to airport

The harness supplies a **flight plan**: departure runway, a simple ideal route
(departure leg → cruise waypoints → approach fix → final approach), target
altitudes and speeds per leg, and the arrival runway. Early on, a built-in
**mission sequencer** handles phase changes and gives the student's autopilot
commands; by the end the student writes the sequencer.

Mission phases (the sequencer's state machine):

```mermaid
stateDiagram-v2
    state "Takeoff roll (6.01–6.02)" as Roll
    state "Rotate (6.02)" as Rotate
    state "Climb (6.03)" as Climb
    state "Enroute (Part V)" as Enroute
    state "Approach (6.04–6.05)" as Approach
    state "Flare (6.06)" as Flare
    state "Rollout (6.07)" as Rollout
    [*] --> Roll
    Roll --> Rotate: airspeed reaches V_R
    Rotate --> Climb: airborne
    Climb --> Enroute: safe altitude
    Enroute --> Approach: approach fix
    Approach --> Flare: flare height
    Flare --> Rollout: touchdown
    Rollout --> [*]: stopped
```

| # | New concept | Student does | Graded on |
|---|---|---|---|
| 6.01 | On the ground | Gear model; hold runway centerline with rudder/nosewheel at low speed | Centerline deviation |
| 6.02 | Takeoff roll and rotation | Full throttle, track centerline, rotate at V_R, hold pitch attitude | No tail strike, liftoff in runway |
| 6.03 | Initial climb | Climb at V_Y to a safe altitude, then hand off to the Part V autopilot | Climb speed tracking |
| 6.04 | Approach: lateral | Intercept and track the extended runway centerline | Lateral error at 1 km out |
| 6.05 | Approach: vertical | Track a 3° glidepath with speed control | Glidepath error |
| 6.06 | Flare and touchdown | Ground effect on; arrest sink rate; touch down mains first in the zone | Sink rate, touchdown point, attitude |
| 6.07 | Rollout | Brakes, centerline tracking, stop on runway | Stop distance, centerline |
| 6.08 | Crosswind landing | Crab on approach, de-crab/slip before touchdown | Side load at touchdown |
| 6.09 | Mission sequencer | Student writes the phase state machine (takeoff → … → stop) | Full mission, calm air |
| 6.10 | Final exam | A → B with wind, shear, turbulence, sensor noise, fuel burn, parameter uncertainty | Pass N of N seeded missions |

---

### How the controller grows

By the end, the student's controller is a stack of nested loops. Each was built
in an earlier chapter and is never thrown away: outer loops just command the
inner ones.

```mermaid
flowchart LR
    FP["Flight plan"] --> SEQ["Mission sequencer<br/>(6.09)"]
    SEQ --> PATH["Path following<br/>(5.06–5.08)"]
    PATH -- course --> HDG["Course / heading loop<br/>(5.04–5.05)"]
    PATH -- altitude --> ALT["Altitude loop<br/>(4.02)"]
    PATH -- airspeed --> SPD["Airspeed loop<br/>(4.04)"]
    HDG -- "φ_cmd" --> ATT["Attitude loops<br/>pitch (Part I), roll (Part II),<br/>yaw damper + β (Part III)"]
    ALT -- "θ_cmd" --> ATT
    ATT -- "δe, δa, δr" --> AC["Aircraft"]
    SPD -- throttle --> AC
    AC -. observations .-> SEQ
```

## 7. Observation policy by Part

| Part | `observations.truth` | `observations.sensors` level | `observations.ref` |
|---|---|---|---|
| I (1.00–1.09) | yes | truth | θ_cmd |
| I (1.10+) | no | nav solution (noisy) | θ_cmd |
| II–III | no | nav solution | φ_cmd, θ_cmd, β_cmd |
| IV | no | nav solution | altitude, airspeed, γ commands |
| V | no | nav solution | heading / course / waypoints |
| VI | no | nav solution | flight plan (+ sequencer commands until 6.09) |

Raw sensors are available as an opt-in from Part III on, but never required.
Truth is always in the logs for grading and post-run analysis.

---

## 8. Grading

- `chapter.yaml` defines scenarios (initial conditions, references, disturbances)
  and metrics with thresholds.
- `flightlab grade` runs each scenario headless across N seeds and prints a
  report: per-metric value vs threshold, pass/fail, the worst run with the
  conditions it drew, and a link to the run logs.
- **Graded for robustness, not for one aircraft.** From 1.02 on, every seed
  draws a slightly different aircraft (`grading.scenarios[].randomize`), so a
  controller tuned against, or computed from, the exact numbers in
  `aircraft/trainer.yaml` isn't enough. The yaml stays the student's model;
  nothing drawn is visible to the controller.
- **Physical causes, not independent coefficients.** The plant varies by
  causes (`sim.simulation.apply_plant`), so the coefficients a cause touches
  move together as they would on a real aircraft:
  - `plant.tail_efficiency` multiplies the tail's share of each coefficient
    (the yaml's `tail` block): stability, pitch damping and elevator power
    together. A value of 1 is the data sheet. This factor is not the tail
    dynamic-pressure ratio η in the yaml's comment.
  - `plant.cg_shift_mac` moves the CG by a fraction of the mean aerodynamic
    chord (MAC). The dynamics then compute the moment of the lift about the
    new CG. This changes C_m0 and C_mα, and C_mq and C_mδe a little.
  - `aero_scale` multiplies one coefficient, for causes that touch only it
    (C_m0, from wing camber and incidence).

  Scaling coefficients one at a time was tried first and dropped: it produced
  aircraft that can't exist, such as weak pitch damping with a strong
  elevator, and those impossible worst cases set the limits.
- **Only what the chapter's lesson needs varies.** Each disturbance and
  uncertainty is a concept with its own chapter, so it stays at the data sheet
  until then:

  | Varies in grading | From | Range | Why then |
  |---|---|---|---|
  | starting θ | 1.01 | ±5° (1.01), ±3° | a controller must not depend on one start |
  | C_m0 (`aero_scale`) | 1.02 | ±25 % | "the model's trim is wrong": the reason for P's steady-state error (1.02) and what integral action fixes (1.04) |
  | tail efficiency (`plant`) | 1.02 | ±10 % | "the aircraft responds more or less than the model": tunings must not fit one exact aircraft |
  | one kick (`kick`) | 1.02 | at 3–5 s, either sign | recovery to trimmed and stable after a disturbance that keeps α = θ (the gusts of 1.12 change α separately) |
  | vertical gusts | 1.12 | — | α ≠ θ is that chapter's concept |
  | airspeed | 1.14 | — | control power ∝ q̄, gain scheduling |
  | CG position | 1.15 | — | CG location and stability |
  | all of the above, wider | 1.18 | — | Part I capstone |

  These ranges are teaching choices, not measured data: big enough that an
  exact-model controller fails, small enough that the chapter's technique
  passes at every worst case. Tail efficiency is among the least certain
  parts of a stability estimate. Weighing the aircraft gives the CG much more
  accurately. So the grader varies the tail, not the CG, to vary how the
  aircraft responds.
- **Worst cases run every time.** Besides its seeded draws, each scenario
  lists named worst cases (`corners`): with two causes, all four combinations
  of their range ends, plus a nose-up and a nose-down kick with a weak tail and
  with a strong tail. Seeds only
  sample the ranges; the worst cases make sure the extremes are always tested.
  A seed always draws the same values, so any failing run can be replayed.
  Each entry under `randomize` is `[low, high]` (uniform) or a fixed number.
  A worst case names `low`, `high` or `mid` for each value it sets.
- **What a pass means:** at the end of every hold the aircraft is *on the
  command* (steady-state error), *trimmed* (pitch rate near zero,
  `residual_rate`) and *stable* (no remaining swing or drift,
  `residual_motion`), on every run, plus the chapter's own checks (overshoot,
  settling, tracking, effort). Later chapters add fidelity (actuators, sensors,
  turbulence) and causes; the same three conditions keep applying.
- 1.01 (Trim) is the exception: a constant trim elevator has exactly one right
  answer, so only the starting angle varies. Its open-loop weakness is what the
  varied trim in 1.02 exposes.
- Standard metric library: rise/settling time, overshoot, steady-state error,
  RMS tracking error, peak deviation, control effort / surface activity, mode
  damping estimate, touchdown sink rate, touchdown position, cross-track error,
  mission completion.
- Grades are local and informational. Progress is stored in `progress.json`.

### 8.1 How the pass criteria are chosen

Each chapter teaches one technique. The limits in its `chapter.yaml` must make
that technique necessary and sufficient:

- The chapter's technique, at a plain reference tuning, passes on every seed
  and every worst case, with margin.
- The previous chapter's technique fails at least one check.
- A student does not need to find one exact gain. A range of gains passes.

**The same checks in every chapter.** Every graded chapter grades the same three
end-of-hold conditions (on command, trimmed, stable). A chapter adds a check
only for the effect it teaches: overshoot from 1.02, settling time from 1.03,
RMS error and the elevator budget from 1.05.

**A limit stays tight.** When a chapter tightens a limit, later chapters keep
the tighter value. A student who passed 1.04 already holds 0.2°, so 1.05 does
not ask for less. A chapter loosens a limit only when the limit conflicts with
the chapter's lesson, and the reason goes next to the limit in `chapter.yaml`.
In Part I, only 1.02 does this: P control cannot reach 1.01's 0.5° on command,
so 1.02 allows 1.5°. From 1.03 on, no limit gets looser. For example, in 1.05
the 15° elevator budget forces K_p down to about 2, because the 7° step into
the doublet costs about K_p × 7° of elevator at once. Plain PID still settles
within 1 s at that gain, so 1.05 keeps the 1 s settling limit.

**Calibration.** The values below are the worst over the seeded runs and the
worst cases, with the plant ranges of §8 (C_m0 ±25 %, tail efficiency
±10 %, start ±3°). `tests/test_pass_criteria.py` checks the pass and fail
results in this table on the grader's seeds. It also checks that each
reference technique passes on 30 more seeds (`pytest -m slow`).

| Chapter | Limits | Reference technique and worst values | Previous technique fails on |
|---|---|---|---|
| 1.02 | on command ≤ 1.5°, overshoot ≤ 60 % | P (K_p 3): 1.23°, 54 %. K_p from about 2.4 to 3.8 passes. | trim only: 6.0° off command. P (K_p 8): 79 % overshoot. |
| 1.03 | + overshoot ≤ 10 %, settling ≤ 1 s | PD (K_p 4, K_d 0.6): 0.96°, 2 %, 0.36 s | P (K_p 2.5): 50 % overshoot, 1.6 s settling |
| 1.04 | on command ≤ 0.2° | PID (K_p 4, K_i 4, K_d 0.6): 0.08°, 4.4 %, 0.38 s | PD: 0.96° off command |
| 1.05 | + RMS error ≤ 0.9°, elevator ≤ 15° | PID (K_p 2, K_i 2.5, K_d 0.3): 0.15°, 5.9 %, 0.66 s, RMS 0.77°, 13.7°. With K_d 0.3, K_p from 1.9 to 2.2 with K_i 2.5 to 3 passes. K_p 1.8 passes with K_i 2.5. | 1.04's PID: 25.9° of elevator |

**Before you loosen a limit**, run `pytest -m slow`. Then confirm both
conditions:

1. The chapter's technique cannot pass at any reasonable tuning.
2. The cause is the limit, not the plant ranges or the scenario.

A looser limit often lets the previous technique pass. Then the chapter no
longer needs the idea that it exists to teach. Change the plant ranges only
together with §8's table, and rerun the calibration for every chapter.

---

## 9. Repository layout

```
flightlab/
  core/          state.py, dynamics.py (pure f), integrator.py, rigs.py
  models/        aero.py, propulsion.py, mass.py, atmosphere.py, ground.py,
                 actuators.py, sensors.py, wind.py (gusts, Dryden)
  scenario/      config loading, references, flight plan, mission sequencer
  analysis/      trim.py, linearize.py, metrics.py
  viz/           app.py (show: start runner + server, open browser, screenshots),
                 runner.py (sim thread, clock, input queue), server.py (HTTP +
                 WebSocket, token), sources.py (live / replay)
    web/         index.html (import map), app.css, js/ (main, connection, store,
                 side_view, plots, theme; later rear, top, map, profile, pfd,
                 chase3d), vendor/ (Preact, htm, signals, uPlot; three.js in M6)
  cli.py
aircraft/trainer.yaml
chapters/<n.nn_name>/{chapter.yaml, GUIDE.md}
student/         chNN_MM.py files, lib/, notes.md
solutions/       instructor reference controllers (kept separate from the student)
tests/           physics sanity tests, chapter solvability tests
runs/            run logs (gitignored)
```

**Dependencies:** Python 3.11+, numpy, scipy, PyYAML, websockets, and a
current web browser (import maps: Chrome/Edge 89+, Firefox 108+, Safari 16.4+).
Vendored client libraries: Preact, htm, @preact/signals, uPlot, three.js (M6).
Extras: `dev` (pytest), `browser` (Playwright, for guide screenshots and the
browser smoke test; then `playwright install chromium`).
Optional: python-control (Bode/root-locus for the curious), numba (speed).

**Harness verification:**
- Viz tests (`tests/test_viewer.py`): static files are served and can't
  escape `web/`; the WebSocket rejects a wrong token; headless protocol checks
  (hello, frames, inputs logged as events, pause/step timing, reset, malformed
  messages ignored); a controller error pauses the run and blocks resume. A
  Playwright smoke test (skipped without Chromium) opens the page, clicks Kick,
  flies with ↑, drags the air arrow and pauses, then checks those inputs
  reached the sim log with no browser console errors.
- Physics tests: energy and momentum sanity checks, trim matches the textbook
  aircraft's published values, open-loop modes (short period, phugoid, Dutch
  roll, roll, spiral) have the expected frequencies and damping.
- Every chapter has an instructor reference solution in `solutions/` that must
  pass `grade`, and the previous chapter's solution must visibly fail or degrade
  on the new chapter. That confirms each chapter actually teaches its one new
  thing.

---

## 10. Support for modern methods (optional, not required)

Modern methods are not part of the curriculum, but a student should be able to
write an LQR, Kalman filter, or MPC in their `controller.py` at any point. **No
changes to the final plant are needed later**, *as long as* the following are
designed in from the start. They're cheap now and painful to retrofit:

1. **Pure dynamics function.** $`\dot{x} = f(x, u, \text{params}, \text{env})`$ with all memory in
   explicit state (§4.3). Linearization, MPC prediction, and EKF propagation
   all need to evaluate the model at arbitrary states. This is the hardest
   property to add after the fact.
2. **Trim and linearization tools** (`flightlab.analysis`): find a trim point for
   a given flight condition, and return A, B, C, D by numerical Jacobians. These
   also help the classical path (root locus / Bode via python-control), so they
   earn their keep either way. Quaternion attitude is handled by linearizing
   about Euler-angle perturbations.
3. **Nominal model vs truth model.** The controller gets a published *nominal*
   model (`info.nominal_model`: parameters + `f`). The truth sim may use
   perturbed parameters (§4.9). Model-based controllers are allowed and fair;
   reading the truth parameters is not possible.
4. **Published sensor statistics.** Noise standard deviations, bias bounds,
   rates, and latencies in `info.sensors` are what a Kalman filter needs.
5. **Smooth aero model.** Sigmoid stall blending, no hard switches or
   discontinuous tables, so Jacobians are meaningful in flight. Ground contact is
   non-smooth, which is realistic and fine.
6. **Sim time independent of wall-clock.** A slow controller (e.g., MPC solving
   an optimization each step) slows the live viz but never changes the result.
   Headless grading is unaffected.
7. **Stable state ordering and named indices** (§4.2), and `observations` fields that are
   stable across chapters.
8. **Raw sensor level** (§4.11) for writing your own estimator.

---

## 11. Build milestones

Build the harness in step with the student's progress — always stay about one
Part ahead of the student.

| Milestone | Delivers | Unlocks |
|---|---|---|
| M1 ✅ | Core 6DOF `f`, RK4, `pitch_gimbal` rig, longitudinal aero, browser viewer (viz server, side view, plots, signal picker, manual mode, kick, wind tunnel panel with airspeed + vertical flow, replay), logging, grader, chapters 1.00–1.05 | Student starts |
| M2 | Actuator models, controller rate/delay, sensors (nav level), gusts, Dryden, tunnel speed profiles, CG/fuel, parameter uncertainty, chapters 1.06–1.18 | Rest of Part I |
| M3 | Lateral aero, `roll_gimbal` and `attitude_gimbal` rigs, rear/top views, attitude indicator, wind tunnel panel lateral flow, Parts II–III | Parts II–III |
| M4 | `heave_pitch` and `longitudinal` rigs, propulsion, stall, ISA atmosphere, scrolling side view, tapes, trim + linearize tools, Part IV | Part IV |
| M5 | `free` rig, map/profile/PFD views, waypoint references, Part V | Part V |
| M6 | Ground/gear model, runways, flight plan, mission sequencer, ground effect, wind shear, crash detection, optional 3D chase view (three.js), Part VI | Part VI |
| M7 (opt.) | Raw sensor level, nominal-model packaging polish, example notebook using `linearize` | Modern methods |

Since M1 already builds the full 6DOF `f` (with lateral terms zeroed or unused),
later milestones add models and rigs, never rewrite the core.
