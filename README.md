# FlightLab

FlightLab teaches flight control one chapter at a time. You write a
controller in Python. A controller is the code that reads the airplane's
sensors and decides how to move its control surfaces. FlightLab supplies the airplane, the
physics, a live viewer and a grader.

In the first chapters, the airplane is held on a stand in a wind tunnel, and
the airplane can only pitch (turn its nose up and down). The later parts of
the course will free the airplane step by step. At the end, the airplane will
have all six degrees of freedom (three directions of movement and three axes
of rotation), and your controller will fly it from one airport to another.
[HARNESS_DESIGN.md](HARNESS_DESIGN.md) describes the whole course.

Chapters 1.00 to 1.05 of Part I are available now. These chapters teach trim
(a fixed elevator setting that holds the nose steady), then proportional (P),
proportional-derivative (PD) and proportional-integral-derivative (PID)
control, and then tuning to follow a schedule of steps and ramps.

## Setup

FlightLab needs Python 3.11 or later.

If you use [uv](https://docs.astral.sh/uv/), run these commands:

```sh
uv sync --extra dev
uv run flightlab list
```

If you use pip, run these commands:

```sh
python3 -m venv .venv
source .venv/bin/activate          # on Windows: .venv\Scripts\activate
pip install -e '.[dev]'
flightlab list
```

`flightlab run` opens the viewer in your web browser. On some systems, such
as WSL (Windows Subsystem for Linux), `flightlab run` cannot open a browser.
On those systems, click the link that `flightlab run` prints in the terminal.

## How it works

Each chapter adds **one** new idea. Use these four commands for each chapter:

```sh
flightlab guide 1.01        # read what is new and what to do
flightlab new 1.01          # make student/ch01_01.py from your previous chapter
flightlab run 1.01          # watch your controller in the live viewer
flightlab grade 1.01        # test your controller against the pass criteria
```

The guides are also in the [`chapters/`](chapters/) folder. GitHub shows the
equations in the guides correctly, so the guides are easier to read there.

Your controller is one class with one method:

```python
from flightlab import DEG, Command, ControllerBase

class Controller(ControllerBase):
    def update(self, observations, dt):
        error = observations.ref.theta - observations.sensors.theta
        self.log("error_deg", error / DEG)       # shows in the live plots
        return Command(elevator=-2.0 * error)
```

## Other commands

```sh
flightlab run 1.00 --open-loop     # no controller: see how the airplane moves alone
flightlab run 1.00 --manual        # fly the airplane yourself (slider or ↑/↓ keys)
flightlab replay latest            # replay your most recent run
flightlab list                     # show the chapters and your progress
```

The viewer starts simple. Each chapter adds the viewer controls that the
chapter needs. In the viewer, you can do these things:

- **Kick** the airplane (push its nose up or down for a short time).
- Change the air in the **wind tunnel**. Drag the blue arrow or use the
  sliders.
- Slow down time.
- Run your controller one step at a time.

### Viewing from another device

By default, the viewer accepts connections only from the computer that runs
`flightlab`. You can watch from a tablet or another computer on the same local
network or Tailscale network. To do this, give `flightlab run` the address of
the computer that runs `flightlab`. Also give a fixed port, so that the address and the port stay
the same from one run to the next:

```sh
flightlab run 1.00 --host 100.x.y.z --port 8770    # this computer's Tailscale address
```

Open the full link that `flightlab run` prints, including the `?token=…`
part. The token changes on every run. Without the token, the page loads but
cannot connect. The viewer needs a
current browser. On an iPad, it needs Safari 16.4 or later.

## For instructors

- **Chapter settings.** Each chapter's setup and pass criteria are in
  `chapters/<id>/chapter.yaml`. The "Pass criteria" section of each guide is
  generated from that file, and a test makes sure that the guide and the file
  agree. After you change a `chapter.yaml`, run
  `python -m flightlab.scenario.criteria` to write the guides' sections
  again. `viewer.unlock` in the same file lists the viewer elements that
  appear from that chapter on. The names are in `VIEWER_FEATURES` in
  `flightlab/scenario/chapter.py`.
- **Airplane.** The airplane's parameters are in `aircraft/trainer.yaml`.
- **Tests.** Run the fast tests with `pytest`. The slow tests grade every
  chapter, so they take several minutes. Run them with `pytest -m slow`. The
  slow tests check that each chapter's technique passes the chapter and that
  the previous chapter's technique fails it. If the previous technique could
  pass, the chapter would not need its new idea.
- **Reference solutions.** The repository does not include the reference
  controllers. A local `solutions/` folder can hold them, named like the
  student files (`ch01_02.py`). When that folder is present, the slow tests
  also grade those controllers.
- **Grading another file.** To grade a controller that is not in `student/`,
  give its file with `--controller`, for example
  `flightlab grade 1.02 --controller solutions/ch01_02.py`. A grade with
  `--controller` does not change the student's progress. `flightlab run` also
  accepts `--controller`, and `--no-save` grades without saving the run logs.
- **Browser test and screenshots.** The browser test, and the hidden `--screenshot` option
  that makes the guide images, need Playwright. To install it, run
  `uv sync --extra dev --extra browser` and then
  `uv run playwright install chromium`.
