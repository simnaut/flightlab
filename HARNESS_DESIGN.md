# FlightLab — Harness Design

FlightLab is a harness for learning flight control step by step. The student
writes one part of the system: the controller. A controller is the code that
reads the aircraft's sensors and decides how to move its control surfaces. The
harness supplies everything else: the aircraft, the physics, the viewer, the
test scenarios and the grading. Each chapter adds exactly one new real-world
problem. The student changes the controller to handle that problem.

In the first chapters, the aircraft is held on a stand in a wind tunnel, and
the aircraft can only pitch (turn its nose up and down). In the last chapters,
the aircraft moves freely in all six degrees of freedom (6DOF): three
directions of movement and three axes of rotation. At the end of the course,
the student's controller takes off from one airport, flies a route and lands
at another airport.

This document describes the full design. Only part of the design is built.
The milestone table in §11 shows which milestones are complete.

---

## 1. Goals and non-goals

**Goals**

- **Very gradual difficulty.** Each chapter teaches one new concept. Between
  two chapters, a student usually changes no more than about 20 lines of the
  controller.
- **Visible physics.** The viewer shows the aircraft, its control surfaces and
  plots of the recent past in real time. The student can see each cause and
  its effect.
- **Real aerospace vocabulary.** The model of the aircraft uses the standard
  stability derivatives ($`C_{m_\alpha}`$, $`C_{m_q}`$, $`C_{m_{\delta_e}}`$, $`C_{l_p}`$, $`C_{n_\beta}`$, …). A stability
  derivative tells how much a force or moment changes when one quantity, such
  as the angle of attack, changes. Because the harness uses these standard
  terms, the equations in a flight-dynamics textbook match the code and the
  simulation.
- **One plant, many rigs.** In control engineering, the *plant* is the system
  that the controller controls: here, the aircraft and its physics. The harness
  has a single 6DOF simulation, and the first milestone builds all of it. A *rig* holds some degrees
  of freedom fixed. The early chapters use rigs to constrain the full
  simulation, so the harness has no separate simplified model. Therefore, later
  chapters never make an earlier lesson wrong.
- **Objective feedback.** Every chapter has pass criteria. The grader tests
  the controller against them without the viewer. Each run starts from a fixed
  seed, which is a number that sets all the random values of the run.
  Therefore, each result repeats exactly. Examples of pass criteria are settling time,
  overshoot, tracking error and sink rate at touchdown.
- **Classical control.** The course teaches classical control in this order:
  proportional (P), proportional-derivative (PD) and
  proportional-integral-derivative (PID) control, cascaded loops (one loop gives commands to another), and
  guidance.

**Non-goals**

- FlightLab is not a game, and it is not a high-fidelity commercial simulator.
  The earth is flat and does not rotate. The harness has one generic aircraft
  with a simple engine.
- No chapter requires modern methods, such as state-space design,
  linear-quadratic regulators (LQR), Kalman filters or model predictive control
  (MPC). But the harness lets a student use these methods (see §10).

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

The simulation loop runs several parts at different fixed rates. All of these
rates are in simulation time:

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

RK4 is the fourth-order Runge-Kutta method, a standard way to step equations of
motion forward in time.

Every result depends only on simulation time, not on the real clock. In a
live run, the Python process runs the simulation at the rate of the real clock
multiplied by the playback speed that the student selects (0.25×, 1×, 4× and
others). The browser only shows the
results. A run without the viewer, such as a grading run, goes as fast as the
computer allows.

### 2.1 Technology choices

**Everything that the student works with is Python**: the controller, the
simulation, the grader and the viewer's server. **The viewer itself runs in
the web browser.**

- **One language for the student.** The student can read the plant code. For
  example, `models/aero.py` contains the same pitching-moment equation as the
  textbook. The student can also set debugger breakpoints in the controller and
  in the simulation, and can change the physics for an experiment. In a
  compiled simulation, the student could not read or change the physics
  without a build system. The browser code
  only presents the results. It contains no physics and no control logic, and
  nothing in it changes the result of a run.
- **Sufficient speed.** On the development computer, one physics step on the
  pitch rig takes about 0.5 ms, including the controller and the logging. Therefore, the simulation runs about 10 times faster
  than real time. That speed is enough for live viewing at 1×. If the
  simulation cannot reach a faster playback speed, the viewer says so. If
  grading many seeds becomes too slow, `numba` (a compiler for numerical
  Python code) can compile the dynamics function later, with no change to any interface.
- **Viewer in the browser.** `flightlab run` starts a local server and opens
  the viewer in the student's browser (§5.1). This choice has these
  advantages:
  - The student installs only Python packages.
  - The viewer works the same on Linux, macOS, Windows and WSL.
  - The student can watch a run from another device.
  - Parts V and VI can use a real 3D renderer (three.js).
- **No build step for students.** The browser code is plain HTML, CSS and
  JavaScript modules. The libraries are copied into the repository: Preact,
  htm and signals for the interface, and uPlot for the plots. The Python
  package includes these files. Students never install Node or run a bundler.
- **Setup with uv.** uv is a tool that manages Python packages and
  environments. The student runs `uv sync` and then
  `uv run flightlab run 1.00`. uv makes the virtual environment and installs
  the dependencies, so a beginner does not have to manage them.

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

- **`observations`** gets more fields from chapter to chapter. A field that a
  chapter does not use is not present. Therefore, the fields show exactly what
  the chapter covers.
  - `observations.t` is the simulation time.
  - `observations.ref` is what the harness asks the aircraft to do, for
    example θ_cmd, a commanded altitude or a flight plan.
  - `observations.sensors` is what the aircraft can measure. The measurements
    are perfect in the early chapters and noisy later.
  - `observations.truth` is the true state. Only the early chapters supply it
    (see §7).
- **`Command`** has these fields: `elevator`, `aileron` and `rudder` (surface
  deflections in radians), `throttle` (0 to 1) and `brake` (0 to 1). A chapter
  ignores the fields that it does not use. If a command is outside a surface's
  limits, the actuator model clips the command. The harness does not reject
  the command, because saturation (a surface at its limit) is part of the
  lesson.
- **`self.log(name, value)`** records a signal that the student chooses. The
  student can add any logged signal to the live plots, and the run log saves
  it. This method is the student's main tool for finding problems.
  Therefore, the student's template file shows it from chapter 1.00, and the
  guides use it from chapter 1.02.

### 3.2 One file per chapter

The student keeps one file for each chapter (`student/ch01_03.py` and so on).
`flightlab new 1.04` makes the file for chapter 1.04. It copies the student's
most recent file from an earlier chapter. If no earlier file exists, it copies
the template `student/ch01_00.py`. The command never overwrites a file that
exists. The files have these uses:

- They keep a record of the student's progress.
- They make it easy to find which change broke something.
- They let the student compare an old controller with a new one on the same
  scenario.

From Part II on, the guides encourage the student to move reusable parts, such
as their own `PID` class or filters, into `student/lib/`.

### 3.3 Command-line interface

```
flightlab list                      # chapters, status (passed / not yet)
flightlab guide 1.03                # print the chapter's guide
flightlab run 1.03                  # live viewer with student controller
flightlab run 1.03 --manual         # fly it yourself (sliders / keyboard)
flightlab run 1.03 --open-loop      # no controller, surfaces neutral (finding trim is 1.01's job)
flightlab grade 1.03                # headless, N seeded scenarios → report
flightlab grade 1.03 --no-save      # grade without saving the run logs
flightlab run 1.03 --controller F   # run the controller in file F instead of student/ch01_03.py
flightlab grade 1.03 --controller F # grade file F (records no progress)
flightlab replay runs/<run-id>      # replay a saved run in the viewer
flightlab compare runs/<a> runs/<b> # overlay two runs' plots (planned, M2)
flightlab new 1.04                  # start next chapter from your 1.03 file
```

---

## 4. Plant (the simulation)

### 4.1 Conventions

Students often make mistakes with these conventions, so the guides state them
clearly.

- The world frame is **NED**: x points north, y points east and z points down.
  The earth is flat and does not rotate.
- The body frame is **FRD**: x points forward, y points along the right wing
  and z points down. The origin is at the center of gravity (CG).
- The code uses radians. The viewer and the plots can show degrees.
- The state stores the attitude as a quaternion, which has no gimbal lock (a
  loss of one axis at ±90° pitch). `observations` also supplies the Euler
  angles roll φ, pitch θ and yaw ψ.
- The surface signs follow the standard conventions:
  - A positive elevator moves the trailing edge down and gives a nose-down
    moment ($`C_{m_{\delta_e}} < 0`$).
  - A positive aileron rolls the aircraft to the right.
  - A positive rudder moves the trailing edge to the left and turns the nose
    to the left ($`C_{n_{\delta_r}} < 0`$).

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

The letter q has three different meanings here:

- $`q`$ is the pitch rate.
- $`q_0 \ldots q_3`$ are the components of the quaternion.
- $`\bar{q}`$ is the dynamic pressure.

To prevent confusion, the code uses the names `q`, `quat` and `qbar`.

The order of the state is fixed and documented. Named indices give access to
each part, for example `flightlab.core.state.IDX.q`. Therefore, a student can later
build models that use the state.

### 4.3 Dynamics core

- The dynamics are the standard rigid-body 6DOF equations, with the forces and
  moments in body axes. A fixed-step RK4 integrator steps them at 200 Hz.
- The dynamics are a **pure function**, which has no hidden state:

  ```math
  \dot{x} = f(x,\, u,\, \text{params},\, \text{env})
  ```

  Every part with memory is in the explicit state. Examples are the
  actuators, the engine lag, the fuel and the sensor delay buffers. Rigs, trim,
  linearization and replay (§10) all need this property.
- The function `f` also calculates the ground contact, as one more force and
  moment (§4.8).

### 4.4 Rigs (fixed degrees of freedom)

The early chapters use a virtual **test rig**, which holds some degrees of
freedom fixed. The rig evaluates the same function `f`. Then the rig sets the
derivatives of the fixed states to zero. A stand rig also sets the velocity of
the air relative to the aircraft.

| Rig | Free states | Air-relative velocity | Used in |
|---|---|---|---|
| `pitch_gimbal` | θ, q | prescribed (tunnel airspeed + gusts) | Part I |
| `roll_gimbal` | φ, p | prescribed | Part II |
| `attitude_gimbal` | φ, θ, ψ, p, q, r | prescribed | Part III |
| `heave_pitch` | θ, q, altitude, vertical speed (forward speed held) | from motion + wind | Part IV (start) |
| `longitudinal` | x, z, u, w, θ, q | from motion + wind | Part IV |
| `free` | everything | from motion + wind | Parts V–VI |

The pivot of a gimbal rig is always at the CG, so gravity puts no torque on
the rig. In the later chapters where the CG moves, the CG moves *relative to
the aerodynamic center*. That movement is what changes the stability.

The pitch stand (`pitch_gimbal`) has mechanical end stops at θ = ±35°, like
the travel limits of a real wind-tunnel stand. The stops have these purposes:

- **Model range.** In Part I, the pitching moment is a linear function of α,
  and on the stand α equals θ. Far from level, this model has no physical
  meaning. The stops keep an unstable controller from turning the aircraft
  over, which would show behavior that no real aircraft has.
- **Euler angles.** The controller reads θ as an Euler angle, which is
  singular at ±90°. The stops keep θ far from that angle.
- **A clear failure.** A controller with too much gain holds the nose against
  a stop. The student sees the failure at once.

The exact angle is not important. Any angle well below 90°, and above the
angles of normal runs, has the same effect. A normal run never reaches a
stop.

Each stop is a stiff spring with a damper, not a rigid limit. The spring
pushes back with 2 × 10⁶ N·m for each radian past the stop. The damper adds
10⁵ N·m·s/rad, but only while the nose moves further into the stop. The stop
is therefore damped to about 83 % of critical damping, at a natural frequency
of about 33 rad/s. The 200 Hz integrator steps this frequency with a large
margin. The spring is one more moment in `f`, so the dynamics function stays
pure and smooth (§4.3). A rigid limit would have to reset θ and q outside
`f`. Because the stop is a spring, the nose can go a little past 35°. With
full nose-up elevator (60°) at 55 m/s, the nose reaches about 38°, and then it
rests at about 36°. The grader has no check for the stops. A controller that
reaches a stop fails the chapter's normal checks.

### 4.5 Aircraft

The aircraft is a generic light trainer with a high wing and tricycle landing
gear. Its mass is about 1000 kg. It stalls at about 25 m/s and cruises at
about 55 m/s. Its parameters come from public textbook data. The student
should use one of these books as a companion text:

- Randal W. Beard and Timothy W. McLain, *Small Unmanned Aircraft: Theory and
  Practice*. This book builds the same 6DOF model chapter by chapter. Its
  autopilot design follows nearly the same order as this harness.
- Brian L. Stevens, Frank L. Lewis and Eric N. Johnson, *Aircraft Control and
  Simulation*.
- Jan Roskam, *Airplane Flight Dynamics and Automatic Flight Controls*.

The parameters are in `aircraft/trainer.yaml`:

- the geometry: wing area S, wingspan b and mean aerodynamic chord c̄;
- the dry mass and inertia;
- the location and capacity of the fuel tank;
- the aerodynamic derivatives;
- the limits of the actuators;
- the engine data;
- the geometry of the landing gear.

### 4.6 Aerodynamics

The aerodynamic coefficients are sums of terms, in stability and body axes:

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

The dynamic pressure $`\bar{q} = \tfrac{1}{2}\rho V^2`$ turns the coefficients
into forces and moments:

```math
L = \bar{q} S C_L, \quad D = \bar{q} S C_D, \quad Y = \bar{q} S C_Y, \qquad
\mathcal{L} = \bar{q} S b\, C_l, \quad M = \bar{q} S \bar{c}\, C_m, \quad N = \bar{q} S b\, C_n
```

On the `pitch_gimbal` rig (Part I), the whole plant becomes one equation. This
equation is the first part of the code that the student reads:

```math
I_{yy}\,\dot{q} = \bar{q}\,S\,\bar{c}\left(C_{m_0} + C_{m_\alpha}\,\alpha + C_{m_q}\,\frac{q\bar{c}}{2V} + C_{m_{\delta_e}}\,\delta_e\right), \qquad \dot{\theta} = q
```

- **Effect of the CG.** The code calculates the moments about the aerodynamic
  reference point and then moves them to the actual CG. Therefore, a CG
  movement changes the effective $`C_{m_\alpha}`$ (the static margin) through
  the physics, not through a changed number.
- **Stall.** A smooth sigmoid function blends a linear model with a flat-plate
  model, as Beard and McLain do. The stall model stays off until a chapter
  teaches stall. The blend is smooth, so the model has derivatives everywhere.
- **Ground effect.** Below a height of one wingspan, the lift coefficient
  increases a little and the induced drag decreases. The landing chapters turn
  this effect on.

### 4.7 Propulsion, mass and atmosphere

- **Engine and propeller.** The engine state $`n`$ follows the throttle command
  $`\delta_t`$ with a first-order lag. A simple model gives the thrust:

  ```math
  T = T_{max}(\rho)\, n \left(1 - \frac{V}{V_{max}}\right), \qquad \dot{n} = \frac{\delta_t - n}{\tau_{eng}}
  ```

  If the thrust line passes above or below the CG, a change of power also
  changes the pitch. The chapter that introduces power turns this offset on.
  P-factor and engine torque are optional additions.
- **Fuel.** The fuel flow is proportional to the throttle. At every step, the
  code calculates the CG and the inertia again from the dry mass and the fuel
  in the tank.
- **Atmosphere.** The air density follows the International Standard
  Atmosphere (ISA) as a function of altitude. In the gimbal chapters, the
  density is constant.

### 4.8 Ground and airports

- The landing gear has three contact points: the nose wheel and two main
  wheels. Each contact point has these parts:
  - a spring and a damper, which give the normal force;
  - rolling friction;
  - brakes, on the main wheels only;
  - steering, on the nose wheel only, linked to the rudder.
- A runway has a heading, a threshold position, a length (about 1200 m), a
  width (30 m) and an elevation. Airport B is about 15 km from airport A, at a
  different elevation.
- **Failures.** The harness detects these failures:
  - a hard landing (the sink rate is above a limit);
  - a tail strike;
  - a touchdown on the nose gear first;
  - a wingtip strike;
  - a departure from the runway;
  - too much speed;
  - a stall below a safe altitude.

  A failure ends the run, and the viewer shows a clear message.

### 4.9 Environment and disturbances

The chapter config turns each of these on or off:

- A steady wind vector. The wind can come from any direction, and it can
  change with altitude (wind shear).
- Discrete gusts, with a step shape or a "1 − cosine" shape (a smooth bump).
  A gust can be vertical, longitudinal or lateral. On the stand rigs, a gust is
  a change in the flow angle of the tunnel. A chapter lists its gusts under
  `gusts`, or `randomize.gust` draws them for each seed.
- Continuous turbulence, from the Dryden model, at light or moderate
  intensity.
- A profile of the tunnel airspeed, for the gimbal rigs: constant, steps or a
  slow sine wave.
- A live change to the air vector, on the stand rigs only (see §5.5). The
  student sets this change in the viewer, and the harness adds it to the air
  vector that the scenario sets.
- Uncertainty in the parameters. The true plant differs from the yaml file by
  physical causes, such as the efficiency of the tail, a CG shift or a single
  coefficient. Each grading run draws new values from its seed (§8).
  Therefore, a controller that is tuned on one run is not enough.
- Scripted kicks: short pulses of pitching moment. A chapter lists them under
  `kicks`, or `randomize.kick` draws them. Kicks are the Part I disturbance
  until gusts arrive in chapter 1.12.

### 4.10 Actuators

Each control surface can have these properties:

- position limits;
- a rate limit;
- a first-order lag (the servo bandwidth);
- an optional deadband or backlash.

Each property comes in its own chapter. The viewer always shows the
**commanded** and the **actual** deflection.

### 4.11 Sensors

The chapter config selects one of three levels:

1. **Truth.** The sensors give the perfect state.
2. **Navigation solution.** This level is the default for most of the course.
   The sensors give what an autopilot's attitude and heading reference system
   (AHRS), inertial navigation system (INS) and air-data computer give: attitude, rates, airspeed, altitude,
   vertical speed, position, ground speed and track. Each value can have
   noise, a bias, a sample rate and a latency.
3. **Raw sensors.** This level is optional, for curious students. The sensors
   are accelerometers, gyros, a magnetometer, GPS, a barometer and a pitot
   tube. No chapter requires this level. It lets a student write their own
   estimator (§10).

`info.sensors` publishes the statistics of the noise and the bias, so they are
not hidden from the student.

---

## 5. Viewer

The viewer is a **browser client**. The Python process that runs the
simulation also serves the viewer. Python owns the simulation and its clock.
The browser draws what Python sends, and it sends back what the student does.
Live runs and replays use the same viewer.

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

- **One process.** `flightlab run 1.03` and `flightlab replay` start one
  Python process. The process serves the viewer on `127.0.0.1`, on a free
  port. It prints the link and opens the link with Python's `webbrowser`
  module. Some systems, such as WSL or a computer without a display, do not
  open a browser. On those systems, the student clicks the printed link.
- **Ending a run.** **Ctrl+C** in the terminal ends the run and saves the log
  for `flightlab replay latest`. If the student closes the browser tab, the run
  continues. If the student reloads the page, the page connects again.
- **Other devices.** `--host <address>` serves the viewer on another network
  interface, for example the computer's Tailscale address, so that the student
  can watch from a tablet. `--port` sets a fixed port, so that the address and
  the port stay the same from one run to the next. The token in the link
  changes on every run. By default, the viewer accepts only
  connections from the same computer.
- **Simulation thread** (`viz/runner.py`). This thread wakes 60 times a
  second. Each time, it applies the queued inputs. Unless the run is paused,
  it then advances the simulation by the elapsed real time multiplied by the
  playback speed. Python, not the browser, holds the state of pause, single
  step (one controller period), playback speed and reset.
  - The simulation advances in whole physics steps of 5 ms. Therefore, each
    advance can go up to one step past its target time. The next advance
    starts from the *target* time, not from the time that the simulation
    reached. Therefore, a playback speed of 1× stays at real time and does not
    slowly get ahead.
  - The thread measures the speed that it actually reaches. If the simulation
    cannot reach the selected speed, the status bar says so.
- **Server thread** (`viz/server.py`). This thread runs an asyncio event loop
  with the `websockets` library. It serves the viewer's files over HTTP, and it
  serves the WebSocket at `/ws` on the same port. About 30 times a second, it
  sends each connected browser the log rows that the simulation recorded since
  that browser's last frame.
- **Locking.** The server reads the log while it holds a lock. The simulation
  thread holds the same lock for at most about 8 ms of physics steps at a time,
  and then it releases the lock. Therefore, the server gets the lock within
  about 8 ms, even when the simulation runs at full speed. The only exception
  is a controller that stops at a breakpoint (see the next item).
- **Breakpoints.** When the student's controller stops at a debugger
  breakpoint, only the simulation thread stops. The server continues to send
  frames. After 0.5 s, it marks the frames as *busy*, and the page shows
  "Waiting for your code". The page does not disconnect.
- **A queue for inputs.** The server never calls `Simulation` directly. The
  server puts each input in a queue. The simulation thread applies the inputs
  between physics steps, and then logs them as events with a time (§5.6).
  Therefore, each input takes effect at a known simulation time, and a replay
  repeats the run exactly.
- **Errors.** A `ControllerError` or a `SimulationError` pauses the run. The
  browser shows the message and the student's traceback, and the terminal
  prints them too. The Play button stays disabled until the student presses
  Reset.

#### Protocol

The browser and the server send JSON messages over one WebSocket. Each message
has a `type` field. The server sends log rows at the log rate of 100 Hz, with a
few dozen channels. At 1×, that rate is about 40 KiB/s, so JSON is fast
enough. Binary `Float64Array` frames are faster, but the harness adds them only
if a later Part needs them. The server sends a NaN value as `null`.

**Server to browser**

| `type` | When | Contents |
|---|---|---|
| `hello` | on connect | protocol version, chapter (id, title, rig, duration), mode (`controller` / `manual` / `open_loop` / `replay`), `live`, controller period, tunnel defaults and slider ranges, manual elevator range, unlocked viewer `features` (§5.3); for replays, the run's duration |
| `frame` | ~30 Hz | `state`: sim time, run state (`running` / `paused` / `finished` / `error`), selected and achieved speed, `busy`, reset `generation`, the error (message + student traceback) if any, and, for live runs, manual mode, manual elevator and the wind tunnel target. `rows`: new log rows in columnar form (`{"t": [...], "theta": [...], "log.error_deg": [...]}`), without the raw `x.*` state-vector channels. `reset: true` means "clear and start over" |

When a browser connects or connects again, and after each reset, the server
first sends the browser a `reset` frame with the last 30 s of the log. The
channels from the student's `self.log()` calls are additional `log.*`
columns. Therefore, the signal
picker finds a new channel when the channel first appears.

The browser's controls are manual mode, the elevator and the air target. When
the browser connects, and after a reset, the browser takes the values of these
controls from `state`. At all other times, the browser's controls set the
values.

**Browser to server**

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

The server ignores a message that it cannot read or does not know. In replay
mode, only the clock messages apply: pause, resume, step, speed and reset.

Later milestones will add these messages:

- `seek`, for replays;
- `overlay`, which shows a previous run's traces faded behind the live traces
  (§5.5);
- new inputs for each Part, such as `gust`, `aileron`, `rudder`, `throttle`
  and lateral flow. Each new input comes with the `Simulation` method that it
  calls.

**Security.** By default, the server accepts connections only from the same
computer (localhost). The link contains a random token, new for each run. The
WebSocket handshake must send this token, and the server compares it in
constant time (the comparison takes the same time for every wrong token).
The token is necessary because any web page can try to open a WebSocket to
localhost. Without the token, another web site could control the student's
run. The viewer's static files need no token, because they are the same for
everyone. With `--host`, anyone who can reach that address can load the page.
But only a person with the printed link can connect to the run.

#### Client

- **No build step.** `flightlab/viz/web/` contains `index.html`, `app.css` and
  JavaScript modules, which the browser loads directly. An import map in
  `index.html` connects each library name (`preact`, `uplot` and the others)
  to one file in `web/vendor/`. `web/vendor/README.md` lists the version,
  source file and license of each library. The Python package includes these
  files. The viewer gets nothing from a CDN, so it works without an internet
  connection. To update a library, a maintainer replaces one file. Nobody
  needs Node.
- **Interface framework.** The interface uses
  [Preact](https://preactjs.com) with [htm](https://github.com/developit/htm)
  and [@preact/signals](https://github.com/preactjs/signals). htm writes the
  page structure in plain JavaScript strings (tagged templates) instead of JSX,
  a syntax that needs a compiler. Preact draws the layout and every control.
  Preact signals are values that tell Preact when they change. Signals hold the
  connection, the run state, the control values and the list of logged
  channels. When a signal changes, Preact draws again only the parts that read
  that signal. The three libraries are about 25 KB together.
- **Drawing outside Preact.** The side view and the plots are plain classes.
  Preact adds them to the page once. A `requestAnimationFrame` loop draws them
  again from the telemetry store (`js/store.js`, which keeps the last 60 s of
  rows), but only when a new frame arrives. Therefore, 30 frames a second
  cost little. The three.js view will use the same method.
- **Plots.** The plots use [uPlot](https://github.com/leeoniya/uPlot) and show
  the last 20 s. When a trace is flat, its vertical range is at least ±1,
  instead of uPlot's default range of 0 to 100.
- **Aircraft views.** The aircraft views are SVG.
  - The side view (`js/side_view.js`) draws in world meters, inside a
    `scale(1,-1)` group. Therefore, the drawing uses x forward and y up, and a
    positive rotation is nose up, with the same sign as θ.
  - The student drags the handle of the air arrow with pointer events, so the
    handle works with a mouse or a touch screen. On touch screens
    (`any-pointer: coarse`), the handle is about twice as big, and an
    invisible grab area around it is larger. While the student drags the
    handle, the view ignores the browser's panning and zooming.
  - The optional 3D chase view (milestone M6) will use three.js.
- **Keyboard.** The ↑ and ↓ keys move the elevator by 0.5°, and the Space
  key centers the elevator. Each of these keys also switches to manual mode.
  These keys work only in a live run. The P key pauses or resumes the run.
- **Files.** The viewer's code is in these files:
  - `main.js`: the signals, the components and the drawing loop;
  - `connection.js`: the WebSocket, which connects again after a failure;
  - `store.js`, `side_view.js` and `plots.js`;
  - `theme.js`: the colors that the other files share.
- **Screenshots for the chapter guides.** The hidden options
  `--screenshot PATH --until T [--kick-at T]` advance the simulation without a
  visible browser. Then Playwright's headless Chromium captures the page.
  Playwright is in the optional `browser` extra, so students do not install
  it.

### 5.2 Layout

This layout shows the viewer when every Part I element is unlocked (§5.3):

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

The viewer shows only what the current chapter needs. Therefore, a beginner
does not see every plot and control in the first chapter. Each chapter's
`chapter.yaml` lists the viewer elements that the chapter **unlocks**. The
viewer shows every element that the current chapter or an earlier chapter
unlocks. Therefore, each element appears when the course needs it, and then it
stays:

```yaml
viewer:
  unlock: [theta_cmd, sim_step]
```

`VIEWER_FEATURES` in `flightlab/scenario/chapter.py` lists the valid names. If
a chapter uses a name that is not in the list, the chapter does not load. The
server sends the full list of unlocked elements in `hello.features`.

| Chapter | Unlocks | Why there |
|---|---|---|
| always | aircraft side view, pitch and elevator plots, Play/Pause, Reset | the minimum to watch the aircraft |
| 1.00 | `manual` | the guide has the student fly by hand |
| 1.01 | `tunnel`: wind tunnel panel, air arrow, α (side view, readout, pitch plot), tunnel plot | the first tunnel exercises (airspeed and swing rate; α = θ + flow angle) |
| 1.02 | `theta_cmd` (command trace and readout), `sim_step` (Step button, playback speed), `kick` | the command starts to change; the guide asks the student to slow down the playback; with feedback, a kick shows how the controller pushes back (before 1.02, the release from 10° in open loop already shows the swing) |
| 1.03 | `pitch_rate` (q plot and readout) | D control feeds back q |
| 1.07–1.08 (planned) | `elevator_cmd` (commanded and actual traces, ghost surface) | rate limits and servo lag make the commanded and actual values differ |

Two parts of the viewer need no unlock:

- The **Your signals** plot and its picker appear when the controller first
  calls `self.log()`.
- `--manual` always shows the manual controls.

When a chapter unlocks an element, the guide says so in a short **New in the
viewer** line under "What's new".

### 5.4 Views by Part

| Part | Aircraft views |
|---|---|
| I (pitch rig) | Side view on the stand: wind arrows (length ∝ airspeed, tilt = gust), velocity vector, α arc, and the elevator. The side view draws small elevator deflections larger than true size (about ×3 near zero, and true size near the limit) |
| II (roll rig) | Rear view: bank angle, aileron deflection |
| III (attitude rig) | Side, rear and top views, attitude indicator |
| IV (longitudinal) | Side view that moves with the aircraft, with a terrain line, and altitude and speed tapes |
| V–VI (free) | Map from above (route, runways, ground track), vertical profile (altitude against distance, glidepath), primary flight display, optional 3D chase camera (three.js) |

### 5.5 Interactive tools

- **Pause, single step and playback speed.**
- **Kick.** A kick applies a short pulse of moment about the free axis. A kick
  is the fastest way to *feel* stability, damping and disturbance rejection.
- **Gust button.** This button starts a discrete gust.
- **Manual mode.** The student moves the surfaces with a slider or the
  keyboard. Therefore, the student can fly the aircraft by hand before the
  student automates the task. The chapter guide at the start of a Part asks the
  student to do this.
- **Overlay of a reference run** (planned, milestone M2). The viewer will show
  a previous run's traces faded behind the live traces.

#### Wind tunnel panel (stand chapters, Parts I–III)

While the aircraft is on a stand, the student can change the air that flows
over it, in real time, and watch the controller respond.

- **Controls:**
  - The **airspeed** slider (for example, 15 to 70 m/s) changes the dynamic
    pressure. Therefore, the control power and the stiffness change with the
    airspeed.
  - The **vertical flow angle** (air that flows up or down, for example ±15°)
    changes α but not θ. A vertical gust has exactly this effect.
  - The **lateral flow angle** (Parts II and III, for example ±15°) gives a
    sideslip angle β. Sideslip rolls the aircraft through the dihedral effect
    ($`C_{l_\beta}`$) and yaws it through weathercock stability
    ($`C_{n_\beta}`$).
  - The **turbulence** slider sets the intensity: off, light or moderate.
  - **Reset air** returns to the air vector that the chapter's scenario sets.
- **Direct changes.** The student can drag the air arrows in the side view,
  and from Part III also in the top and rear views. The length of an arrow
  shows the airspeed, and its tilt shows the flow angle.
- **Sudden or smooth.** A switch selects whether a change happens at once,
  like a sharp-edged gust, or over about one second. The switch is named
  *Sudden*, not *Step*, because **Step** is the button that advances the run by
  one controller update.
- **Cause and effect in the plots.** The airspeed and the flow angles have
  their own plot traces. Therefore, the student sees the change to the air on
  the same time axis as its effects: α jumps, θ dips, the elevator moves and θ
  recovers.
- **Available from chapter 1.01.** Chapter 1.00 keeps the viewer minimal. The
  panel arrives before the gust and airspeed chapters, so that the student can
  try these disturbances by hand in "Observe first". For example, before
  chapter 1.12, the student can tilt the air and *see* that their PID does not
  reject the change. Each chapter guide lists specific experiments under
  "Things to try".
- **What the controller sees.** The air vector is a disturbance, not an
  observation. The controller learns about the air only through its effect on
  the aircraft. From chapter 1.14 on, the controller also gets the airspeed
  from an airspeed sensor, as on a real aircraft.
- **Free-flight chapters** (Parts IV–VI) keep the gust button but not the
  panel. In those chapters, the scenario sets the wind.

### 5.6 Logging and replay

The harness saves a run log for these runs:

- every graded run;
- every live run that lasts more than 1 s of simulation time, when the run
  ends (Ctrl+C) or when the student resets it.

A live run's log goes in `runs/<timestamp>_<chapter>_<label>/`. The grader
puts the logs of one grade in one folder, `runs/<timestamp>_<chapter>_grade/`,
with one subfolder for each run. Each log has two files:

- `data.npz` has the full state, the commands and the student's telemetry;
- `meta.json` has the complete config, the seed and the events.

The log records each interactive input as an event with a time. The interactive inputs are the wind tunnel panel, kicks,
the gust button and manual surface commands. Therefore, a replay repeats the
run exactly. A run with interactive inputs has the mark *sandbox*. Grading
always uses the scripted scenarios, without the viewer.

A replay uses the same browser viewer. The viewer gets its data from the saved
log instead of a live simulation. A notebook can also load a log for analysis.

---

## 6. Chapters

Each chapter is a folder:

```
chapters/1.04_integral/
  chapter.yaml     # rig, enabled effects, observations fields, scenarios, pass criteria,
                   # viewer elements unlocked (§5.3)
  GUIDE.md         # what's new, observe first, the physics, your task, pass criteria,
                   # things to try, questions
```

Every `GUIDE.md` has these sections:

1. **What's new**: the one thing that changed, and why real aircraft have it.
2. **Observe first**: the student runs the previous controller on the new
   chapter and describes what goes wrong. This step starts the work of every
   chapter.
3. **Why it behaves this way**: the physics that explains what the student
   saw, with references to the textbooks. In chapters 1.00 to 1.05, a student
   can pass by tuning alone. The physics explains each new term of the
   controller and lets the student calculate gains before tuning. From the
   later chapters of Part I on, such as gain scheduling (1.14) and the CG
   chapters (1.15 and 1.16), the student needs the physics to design the
   controller.
4. **Your task**: what the student implements.
5. **Pass criteria**: the numbers that the grader tests. A program writes this
   section from `chapter.yaml` (§8).
6. **Things to try**: experiments, such as a kick, a gain multiplied by 2, or
   the new effect turned off.
7. **Questions**: short questions about the concepts. The student writes the
   answers in `student/notes.md`.

Chapter 1.00 is an introduction. Its guide has "Observe" instead of "Observe
first", and it has no pass criteria and no "Things to try".

The "Graded on" column below gives the planned checks. For chapters 1.01 to
1.05, the column gives the actual limits. For each later chapter, the exact
limits will come from calibration with that chapter's reference technique
(§8.1).

The course has six Parts. With each Part, the aircraft gets more freedom:

```mermaid
flowchart LR
    P1["<b>Part I</b><br/>Pitch stand<br/>1 DOF: θ"] --> P2["<b>Part II</b><br/>Roll stand<br/>1 DOF: φ"]
    P2 --> P3["<b>Part III</b><br/>3-axis stand<br/>rotations only"]
    P3 --> P4["<b>Part IV</b><br/>Longitudinal flight<br/>x, z, θ"]
    P4 --> P5["<b>Part V</b><br/>Free flight<br/>6 DOF"]
    P5 --> P6["<b>Part VI</b><br/>Airport A to B<br/>6 DOF + ground"]
```

### Part I — Pitch on a gimbal (one degree of freedom: θ)

The aircraft is on a stand in a wind tunnel. The airspeed is constant, and the
pivot is at the CG. Only the elevator has an effect.

| # | New concept | Student does | Graded on |
|---|---|---|---|
| 1.00 | Meet the harness | Run open loop and watch the aircraft settle; fly by hand in manual mode | — (introduction) |
| 1.01 | Trim | Return a constant elevator that holds θ = 0 (found by experiment and by calculation) | On command ≤ 0.5°, trimmed, stable |
| 1.02 | Proportional control | $`\delta_e = -K_p(\theta_{cmd} - \theta)`$; see the steady-state error from $`C_{m_0}`$ and the oscillation at high gain | On command ≤ 1.5°, overshoot ≤ 60 % |
| 1.03 | Derivative (damping) | Add feedback of the pitch rate q; see the overshoot go away | Overshoot ≤ 10 %, settling ≤ 1 s |
| 1.04 | Integral action | PID; the steady-state error goes away | On command ≤ 0.2° |
| 1.05 | Step and ramp tracking | A command schedule of steps and ramps; tune for a compromise | RMS error ≤ 0.9°, elevator ≤ 15° |
| 1.06 | Surface limits | Saturation causes integrator windup; implement anti-windup | Recovery from a large step without a very large overshoot |
| 1.07 | Rate limits | The elevator cannot move instantly; tune again | Same as 1.05, with a rate limit |
| 1.08 | Servo lag | First-order actuator lag; see how the phase loss causes oscillation | A simple measure of the stability margin (no sustained oscillation) |
| 1.09 | Discrete time | The controller rate drops to 20 Hz, with a delay of one step for the calculation | Same as 1.05, at 20 Hz |
| 1.10 | Sensor noise | Noisy θ and q; a raw derivative jumps from step to step; filter it | Elevator activity (RMS of the δe rate) below a limit |
| 1.11 | Sensor bias | A constant bias on θ; learn what integral action cannot correct | Explain the bias, and pass with a design that allows for it |
| 1.12 | Vertical gusts | α ≠ θ in grading for the first time; discrete gusts | Peak θ deviation for each gust |
| 1.13 | Turbulence | Continuous Dryden turbulence | RMS θ error |
| 1.14 | Airspeed changes | The tunnel speed changes; control power $`\propto \bar{q}`$; gain scheduling | The same response at all speeds |
| 1.15 | CG location | The CG moves aft toward the neutral point; the airframe is less stable | Pass at 3 CG positions |
| 1.16 | Relaxed stability | The CG is aft of the neutral point; the aircraft is unstable in open loop | Stable at an unstable CG (the "fly-by-wire" chapter) |
| 1.17 | Fuel burn | The CG and the inertia change during the run | Pass over the full fuel range |
| 1.18 | Part I capstone | Everything on, random seeds, uncertain parameters | Pass all of the seeded scenarios |

### Part II — Roll on a gimbal (one degree of freedom: φ)

Part II is short. The student uses their PID class again on a new axis. This
Part shows how well the student can use the same skills on a new problem, and it starts the
student's `student/lib/`.

| # | New concept | Student does | Graded on |
|---|---|---|---|
| 2.01 | Roll dynamics | Open loop: roll damping ($`C_{l_p}`$) makes the roll rate settle, not the angle | — |
| 2.02 | Roll rate control | A loop from aileron to p | p tracking |
| 2.03 | Bank angle hold | An outer φ loop around the inner p loop: the **first cascade** | φ steps, settling |
| 2.04 | Roll with realism | Limits, lag, noise and gusts, all on together | Part II capstone |

### Part III — Attitude on a 3-axis gimbal (rotations only)

| # | New concept | Student does | Graded on |
|---|---|---|---|
| 3.01 | Three axes at once | Run the Part I and Part II controllers together; yaw is free | — |
| 3.02 | Euler angles and coupling | See how roll changes the pitch and yaw rates; φ, θ, ψ compared with p, q, r | Hold the attitude during kicks on other axes |
| 3.03 | Adverse yaw | The aileron causes yaw; add a link from aileron to rudder | Sideslip during a roll |
| 3.04 | Dutch roll and yaw damper | A yaw and roll oscillation with little damping; washout yaw damper | Dutch roll damped within 2 cycles |
| 3.05 | Sideslip hold | The rudder holds β = 0 during lateral gusts | Peak β |
| 3.06 | Attitude capstone | All three axes, with disturbances and noise | Pass all of the seeded scenarios |

### Part IV — Longitudinal flight (released from the stand)

| # | New concept | Student does | Graded on |
|---|---|---|---|
| 4.01 | Heave and pitch rig | The forward speed is held; the aircraft can rise and fall. When lift ≠ weight, the aircraft climbs or sinks | — |
| 4.02 | Altitude hold | Cascade: altitude → θ_cmd → the student's pitch controller | Altitude steps |
| 4.03 | Free longitudinal motion, open loop | The speed is free: see the **phugoid** (a slow exchange of speed and altitude) and the short-period mode | — |
| 4.04 | Throttle and airspeed | A loop from throttle to airspeed | Airspeed steps |
| 4.05 | Coupling | The elevator changes the speed, and the throttle changes the altitude; thrust-line offset | Altitude and speed held together |
| 4.06 | Climbs and descents | Track a commanded flight-path angle or vertical speed | Profile tracking |
| 4.07 | Stall awareness | The stall model is on; protect against low speed and high α | No stall during the profile |
| 4.08 | Air density that changes with altitude | The density changes with altitude; review gain scheduling | Profile at two altitudes |
| 4.09 | Longitudinal capstone | Wind, turbulence, noise and fuel burn | Pass all of the seeded scenarios |

### Part V — Full 6DOF flight

| # | New concept | Student does | Graded on |
|---|---|---|---|
| 5.01 | Free flight, open loop | The spiral mode and the Dutch roll mode in free flight | — |
| 5.02 | Wings level, with altitude and speed hold | Combine Parts III and IV | Hold for 2 min with gusts |
| 5.03 | Coordinated turns | Bank to turn; the rudder keeps β ≈ 0; the elevator holds the altitude in the turn | Altitude loss and β in turns |
| 5.04 | Heading hold | Cascade: heading → φ_cmd → the bank controller | Heading steps |
| 5.05 | Wind and course | The heading differs from the ground track; track a course over the ground | Course error in a crosswind |
| 5.06 | Straight-line path following | Follow a line between two points (cross-track error) | RMS cross-track error |
| 5.07 | Waypoint navigation | Fly through a list of waypoints in order; start each turn early | Route completed, cross-track error |
| 5.08 | 3D path following | Follow waypoints with a schedule of altitudes and speeds | 3D tracking error |
| 5.09 | 6DOF capstone | A full route in the air, with wind, turbulence and noise | Pass all of the seeded scenarios |

### Part VI — Airport to airport

The harness supplies a **flight plan**. The flight plan has these parts:

- the departure runway;
- a simple ideal route: a departure leg, cruise waypoints, an approach fix and
  a final approach;
- a target altitude and a target speed for each leg;
- the arrival runway.

At first, a **mission sequencer** in the harness changes from one phase of the
flight to the next, and gives commands to the student's autopilot. By the end
of the Part, the student writes the sequencer.

The sequencer is a state machine with these phases:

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
| 6.01 | On the ground | Gear model; hold the runway centerline with the rudder and the nose wheel at low speed | Centerline deviation |
| 6.02 | Takeoff roll and rotation | Full throttle, track the centerline, rotate at the rotation speed V_R, hold the pitch attitude | No tail strike, liftoff on the runway |
| 6.03 | Initial climb | Climb at the best rate-of-climb speed V_Y to a safe altitude, then give control to the Part V autopilot | Climb speed tracking |
| 6.04 | Approach: lateral | Intercept and track the extended runway centerline | Lateral error at 1 km from the runway |
| 6.05 | Approach: vertical | Track a 3° glidepath, with speed control | Glidepath error |
| 6.06 | Flare and touchdown | Ground effect on; reduce the sink rate; touch down on the main wheels first, in the touchdown zone | Sink rate, touchdown point, attitude |
| 6.07 | Rollout | Brakes, centerline tracking, stop on the runway | Stop distance, centerline |
| 6.08 | Crosswind landing | Crab on the approach; remove the crab or slip before touchdown | Side load at touchdown |
| 6.09 | Mission sequencer | The student writes the state machine of the phases (takeoff to stop) | Full mission, calm air |
| 6.10 | Final exam | A to B, with wind, wind shear, turbulence, sensor noise, fuel burn and uncertain parameters | Pass all of the seeded missions |

---

### How the controller grows

At the end of the course, the student's controller is a set of nested loops.
The student builds each loop in an earlier chapter and keeps it. An outer loop
only gives commands to the loops inside it.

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

## 7. Observations in each Part

| Part | `observations.truth` | `observations.sensors` level | `observations.ref` |
|---|---|---|---|
| I (1.00–1.09) | yes | truth | θ_cmd |
| I (1.10+) | no | navigation solution (noisy) | θ_cmd |
| II–III | no | navigation solution | φ_cmd, θ_cmd, β_cmd |
| IV | no | navigation solution | altitude, airspeed and flight-path angle γ commands |
| V | no | navigation solution | heading, course or waypoints |
| VI | no | navigation solution | flight plan (and sequencer commands until 6.09) |

From Part III on, a student can choose to use the raw sensors, but no chapter
requires them. The logs always contain the true state, for grading and for
analysis after the run.

---

## 8. Grading

- **Scenarios and checks.** `chapter.yaml` defines the scenarios (initial
  conditions, references and disturbances) and the checks. Each check is a
  metric with a limit.
- **The grading report.** `flightlab grade` runs each scenario without the
  viewer, once for each seed and once for each worst case. Then it prints a
  report with these parts:
  - the worst value of each metric over all runs, and its limit;
  - pass or fail;
  - for each check that fails, the worst run and the values that it drew;
  - the folder of the run logs.
- **Graded for robustness, not for one aircraft.** From chapter 1.02 on, each
  seed draws a slightly different aircraft (`grading.scenarios[].randomize`).
  Therefore, a controller that fits the exact numbers in
  `aircraft/trainer.yaml` is not enough, whether the student tunes it or
  calculates it. The yaml file stays the student's model of the aircraft. The
  controller cannot see the values that a run draws.
- **Physical causes, not independent coefficients.** The plant changes through
  physical causes (`sim.simulation.apply_plant`). Therefore, the coefficients
  that one cause affects change together, as on a real aircraft:
  - `plant.tail_efficiency` multiplies the tail's part of each coefficient
    (the `tail` block of the yaml file). The stability, the pitch damping and
    the elevator power change together. A value of 1 gives the data sheet.
    This factor is not the same as the tail's dynamic-pressure ratio η that a
    comment in the yaml file gives.
  - `plant.cg_shift_mac` moves the CG by a fraction of the mean aerodynamic
    chord (MAC). The dynamics then calculate the moment of the lift about the
    new CG. This shift changes C_m0 and C_mα, and it changes C_mq and C_mδe a
    little.
  - `aero_scale` multiplies one coefficient. It is for a cause that affects
    only that coefficient. An example is C_m0, which comes from the camber and
    the incidence of the wing.

  If the grader changed each coefficient on its own, it would make aircraft
  that cannot exist, such as an aircraft with weak pitch damping and a strong
  elevator. Those impossible aircraft would become the worst cases, and they
  would set the limits.
- **Each chapter varies only what its lesson needs.** Each disturbance and each
  uncertainty is a concept with its own chapter. Until that chapter, it stays
  at the data-sheet value:

  | Varies in grading | From | Range | Why then |
  |---|---|---|---|
  | starting θ | 1.01 | ±5° (1.01), ±3° | a controller must not depend on one start |
  | C_m0 (`aero_scale`) | 1.02 | ±25 % | "the model's trim is wrong": the cause of P's steady-state error (1.02), which integral action corrects (1.04) |
  | tail efficiency (`plant`) | 1.02 | ±10 % | "the aircraft responds more or less than the model": a tuning must not fit only one exact aircraft |
  | one kick (`kick`) | 1.02 | at 3–5 s, either sign | the aircraft must return to trimmed and stable after a disturbance that keeps α = θ (the gusts of 1.12 change α separately) |
  | vertical gusts | 1.12 | — | α ≠ θ is the concept of that chapter |
  | airspeed | 1.14 | — | control power ∝ q̄, gain scheduling |
  | CG position | 1.15 | — | CG location and stability |
  | all of the above, wider | 1.18 | — | Part I capstone |

  These ranges are choices for teaching, not measured data. Each range is
  large enough that a controller built for the exact model fails. Each range is
  also small enough that the chapter's technique passes at every worst case.
  The efficiency of the tail is among the least certain parts of an estimate
  of stability. But the CG is known much more accurately, because the aircraft
  can be weighed. Therefore, the grader changes the tail, not the CG, to change
  how the aircraft responds.
- **Worst cases in every grade.** In addition to its seeded runs, each
  scenario from chapter 1.02 on lists named worst cases (`corners`). In a scenario with two causes,
  the worst cases are the four combinations of the ends of their ranges. A
  scenario with a kick has four worst cases: a nose-up kick and a nose-down
  kick, each with a weak tail and with a strong tail. The seeds only take
  samples from the ranges. The worst cases make sure that every grade tests the
  ends of the ranges.
- **Repeatable runs.** A seed always draws the same values. Therefore, a
  student can replay any run that fails.
- **Ranges in the yaml file.** Each entry under `randomize` is either
  `[low, high]` (a uniform range) or a fixed number. A worst case gives `low`,
  `high`, `mid` or a fixed number for each value that it sets.
- **What a pass means.** A hold is a period in which the command stays
  constant. At the end of every hold, on every run, the aircraft
  must be in these three conditions:
  - *on command*: the steady-state error is small;
  - *trimmed*: the pitch rate is near zero (`residual_rate`);
  - *stable*: no swing or drift remains (`residual_motion`).

  The chapter's own checks also apply, such as overshoot, settling time,
  tracking and control effort. Later chapters add more realism (actuators,
  sensors, turbulence) and more causes, and the same three conditions still
  apply.
- **The exception: chapter 1.01 (Trim).** A constant trim elevator has exactly
  one right value. Therefore, only the starting angle changes in 1.01. A
  constant elevator has no feedback, and chapter 1.02 shows this weakness when
  the trim changes from run to run.
- **Metric library.** The standard metrics are rise time, settling time,
  overshoot, steady-state error, RMS tracking error, peak deviation, control
  effort and surface activity, an estimate of mode damping, sink rate at
  touchdown, touchdown position, cross-track error and mission completion.
- **Local grades.** Grades are only for the student's information, and they
  stay on the student's computer. `progress.json` stores the progress.

### 8.1 How the pass criteria are chosen

Each chapter teaches one technique. The limits in the chapter's
`chapter.yaml` must make that technique both necessary and sufficient:

- The chapter's technique, with a plain reference tuning, passes on every seed
  and every worst case, with margin.
- The previous chapter's technique fails at least one check.
- A student does not need to find one exact gain. A range of gains passes.

**The same checks in every chapter.** Every graded chapter tests the same three
conditions at the end of each hold: on command, trimmed and stable. A chapter
adds a check only for the effect that the chapter teaches. Overshoot comes in
1.02, settling time in 1.03, and RMS error and the elevator budget in 1.05.

**A limit stays tight.** When a chapter tightens a limit, the later chapters
keep the tighter value. For example, a student who passed 1.04 already holds
the error within 0.2°, so 1.05 does not ask for less. A chapter loosens a limit
only when the limit conflicts with the chapter's lesson. Then the reason goes
next to the limit in `chapter.yaml`.

In Part I, only 1.02 loosens a limit. P control cannot reach 1.01's limit of
0.5° on command, so 1.02 allows 1.5°. From 1.03 on, no limit gets looser.
For example, in 1.05 the elevator budget of 15° forces K_p down to about 2.
The 7° step into the doublet immediately costs about K_p × 7° of elevator.
Plain PID still settles within 1 s at that gain, so 1.05 keeps the settling
limit of 1 s.

**Calibration.** The values in the table are the worst values over the seeded
runs and the worst cases, with the plant ranges of §8 (C_m0 ±25 %, tail
efficiency ±10 %, start ±3°). `tests/test_pass_criteria.py` tests the pass and
fail results in this table on the grader's seeds. It also tests that the
technique of each chapter from 1.02 on passes on 30 more seeds
(`pytest -m slow`). The environment variable `FLIGHTLAB_SEEDS` changes the
number of seeds.

| Chapter | Limits | Reference technique and worst values | Previous technique fails on |
|---|---|---|---|
| 1.02 | on command ≤ 1.5°, overshoot ≤ 60 % | P (K_p 3): 1.23°, 54 %. K_p from about 2.4 to 3.8 passes. | trim only: 6.0° off command. P (K_p 8): 79 % overshoot. |
| 1.03 | + overshoot ≤ 10 %, settling ≤ 1 s | PD (K_p 4, K_d 0.6): 0.96°, 2 %, 0.36 s | P (K_p 3, the 1.02 reference): 54 % overshoot, 1.8 s settling |
| 1.04 | on command ≤ 0.2° | PID (K_p 4, K_i 4, K_d 0.6): 0.08°, 4.4 %, 0.38 s | PD: 0.96° off command |
| 1.05 | + RMS error ≤ 0.9°, elevator ≤ 15° | PID (K_p 2, K_i 2.5, K_d 0.3): 0.15°, 5.9 %, 0.66 s, RMS 0.77°, 13.7°. With K_d 0.3, K_p from 1.9 to 2.2 with K_i 2.5 to 3 passes. K_p 1.8 passes with K_i 2.5. | 1.04's PID: 25.9° of elevator |

**Before you loosen a limit**, run `pytest -m slow`. Then make sure that both
of these conditions are true:

1. The chapter's technique cannot pass with any reasonable tuning.
2. The cause is the limit, not the plant ranges or the scenario.

A looser limit often lets the previous technique pass. Then the chapter no
longer needs the idea that it exists to teach. If you change the plant ranges,
also change the table in §8, and do the calibration again for every chapter.

---

## 9. Repository layout

This layout includes the files that later milestones will add. For example,
`analysis/trim.py`, `analysis/linearize.py`, `models/ground.py`,
`models/actuators.py`, `models/sensors.py` and `models/wind.py` do not exist
yet.

```
flightlab/
  core/          state.py, dynamics.py (pure f), integrator.py, rigs.py
  models/        aero.py, propulsion.py, mass.py, atmosphere.py, ground.py,
                 actuators.py, sensors.py, wind.py (gusts, Dryden)
  scenario/      chapter.py (config loading), criteria.py (guide pass criteria),
                 reference.py, tunnel.py; later flight plan, mission sequencer
  analysis/      trim.py, linearize.py, metrics.py
  viz/           app.py (show: start runner + server, open browser, screenshots),
                 runner.py (sim thread, clock, input queue), server.py (HTTP +
                 WebSocket, token), sources.py (live / replay)
    web/         index.html (import map), app.css, js/ (main, connection, store,
                 side_view, plots, theme; later rear, top, map, profile, pfd,
                 chase3d), vendor/ (Preact, htm, signals, uPlot; three.js in M6)
  sim/           simulation.py (Simulation, apply_plant), log.py (RunLog),
                 observations.py
  cli.py, grade.py, controller.py (ControllerBase, Command), loader.py, paths.py
aircraft/trainer.yaml
chapters/<n.nn_name>/{chapter.yaml, GUIDE.md}
student/         chNN_MM.py files, lib/, notes.md
solutions/       instructor reference controllers (local only, not published)
tests/           physics sanity tests, chapter solvability tests
runs/            run logs (gitignored)
```

**Dependencies.** FlightLab needs these:

- Python 3.11 or later, numpy, PyYAML and websockets;
- a current web browser that supports import maps: Chrome or Edge 89 or
  later, Firefox 108 or later, or Safari 16.4 or later.

The repository includes copies of the browser libraries: Preact, htm,
@preact/signals, uPlot, and three.js from milestone M6. The package has two
extras:

- `dev`: pytest;
- `browser`: Playwright, for the guide screenshots and the browser smoke
  test. After you install this extra, run `playwright install chromium`.

Two packages are optional: python-control, for Bode plots and root loci, and
numba, for speed.

**Tests of the harness:**

- **Viewer tests** (`tests/test_viewer.py`).
  - The server serves the static files, and a request cannot reach a file
    outside `web/`.
  - The WebSocket rejects a wrong token.
  - Tests without a browser check the protocol: the hello message, the
    frames, inputs logged as events, the timing of pause and step, reset, and
    messages that the server cannot read.
  - An error in the controller pauses the run and blocks resume. A reset still
    works when the controller's `reset` fails.
  - Values that are not finite become `null`.
  - The server reports a port that is already in use.
  - The viewer elements accumulate from chapter to chapter, and an unknown
    element name is rejected.
  - A Playwright smoke test opens the page, clicks Kick, flies with the ↑ key,
    drags the air arrow and pauses. Then it tests that these inputs reached the
    simulation log and that the browser console shows no errors. Without
    Chromium, the test is skipped.
- **Physics tests** (`tests/test_physics.py`). These tests check the dynamics
  function and the pitch stand:
  - The conversions between Euler angles and quaternions are correct.
  - The stand trims where the pitching moment is zero, and an upflow moves the
    trim pitch.
  - The short period matches a calculation by hand.
  - The stand holds every degree of freedom except pitch, and its end stops
    hold.
  - The dynamics function is pure.
  - Without air, the aircraft falls freely.
  - A forward CG increases the stability.

  Later milestones will add tests of energy and momentum, of the trim against
  the published values for the textbook aircraft, and of the free-flight modes
  (phugoid, Dutch roll, roll and spiral).
- **Grading tests** (`tests/test_grading.py`). These tests check how the
  grader draws values from the ranges, the worst cases, the effect of tail
  efficiency and of a CG shift, gusts, kicks, the end-of-hold checks and the
  rejection of faulty settings in `chapter.yaml`.
- **Controller interface tests** (`tests/test_controller_api.py`). These tests
  check the error messages for a faulty controller, the observations and the
  student's telemetry, the controller rate and the saving and loading of a run log.
- **Reference tests** (`tests/test_reference.py`). These tests check the
  command schedules: steps, ramps and the detection of holds.
- **Chapter tests.** `tests/test_pass_criteria.py` writes simple controllers
  for each chapter's technique and for the previous chapter's technique. It
  tests that the chapter's technique passes the chapter and that the previous
  technique fails it. Therefore, each chapter really teaches its one new
  thing. When the local `solutions/` folder contains the instructor reference
  solutions, `tests/test_chapters.py` grades them in the same way. Both tests
  grade every chapter, so they run only with `pytest -m slow`. The fast tests
  check that each guide's "Pass criteria" section matches its `chapter.yaml`.

---

## 10. Support for modern methods (optional, not required)

The course does not teach modern methods. But a student can write an LQR, a
Kalman filter or MPC in their controller at any point. **The final plant will
need no changes for these methods**, *if* the harness has the properties below
from the start. These properties cost little now, but they are difficult to
add later:

1. **A pure dynamics function.** $`\dot{x} = f(x, u, \text{params}, \text{env})`$ keeps all memory in
   the explicit state (§4.3). Linearization, prediction in MPC and propagation
   in an extended Kalman filter (EKF) all evaluate the model at any state. This
   property is the most difficult one to add later.
2. **Tools for trim and linearization** (`flightlab.analysis`). One tool finds
   a trim point for a given flight condition. Another tool calculates the
   matrices A, B, C and D with numerical Jacobians. These tools also help the
   classical methods, such as root locus and Bode plots with python-control.
   Therefore, they are useful in both cases. For a quaternion attitude, the
   tool linearizes about small changes of the Euler angles.
3. **A nominal model and a true model.** The controller gets a published
   *nominal* model (`info.nominal_model`: the parameters and `f`). The true
   simulation can use changed parameters (§4.9). A controller that uses the
   model is allowed and fair. A controller cannot read the true parameters.
4. **Published sensor statistics.** `info.sensors` gives the standard
   deviations of the noise, the bounds of the bias, the rates and the
   latencies. A Kalman filter needs these values.
5. **A smooth aerodynamic model.** The stall uses a sigmoid blend, with no
   sudden switches and no tables with jumps. Therefore, the Jacobians are
   meaningful in flight. The ground contact is not smooth, which is realistic
   and acceptable.
6. **Simulation time that does not depend on the real clock.** A slow
   controller, such as MPC that solves an optimization at each step, slows the
   live viewer. But it never changes the result. Grading without the viewer is
   not affected.
7. **A fixed order of the state, with named indices** (§4.2), and
   `observations` fields that stay the same from chapter to chapter.
8. **The raw sensor level** (§4.11), for a student who writes their own
   estimator.

---

## 11. Build milestones

The harness is built in step with the student's progress. The harness always
stays about one Part ahead of the student.

| Milestone | Status | Delivers | Unlocks |
|---|---|---|---|
| M1 | Complete | Core 6DOF `f`, RK4, `pitch_gimbal` rig, longitudinal aerodynamics, browser viewer (viewer server, side view, plots, signal picker, manual mode, kick, wind tunnel panel with airspeed and vertical flow, replay), logging, grader, chapters 1.00–1.05 | The student starts |
| M2 | Partly built: uncertain parameters and scripted gusts | Actuator models, controller rate and delay, sensors (navigation level), gusts, Dryden turbulence, tunnel speed profiles, CG and fuel, uncertain parameters, chapters 1.06–1.18 | The rest of Part I |
| M3 | Not started | Lateral aerodynamics, `roll_gimbal` and `attitude_gimbal` rigs, rear and top views, attitude indicator, lateral flow in the wind tunnel panel, Parts II–III | Parts II–III |
| M4 | Not started | `heave_pitch` and `longitudinal` rigs, propulsion, stall, ISA atmosphere, side view that moves with the aircraft, tapes, trim and linearization tools, Part IV | Part IV |
| M5 | Not started | `free` rig, map, profile and primary flight display views, waypoint references, Part V | Part V |
| M6 | Not started | Ground and gear model, runways, flight plan, mission sequencer, ground effect, wind shear, crash detection, optional 3D chase view (three.js), Part VI | Part VI |
| M7 (optional) | Not started | Raw sensor level, better packaging of the nominal model, example notebook that uses the linearization tool | Modern methods |

M1 already builds the full 6DOF function `f`, with the lateral terms set to
zero or unused. Therefore, the later milestones add models and rigs, and they
never rewrite the core.
