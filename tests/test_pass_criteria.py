"""The pass criteria still mean what HARNESS_DESIGN.md §8.1 says they mean.

Every chapter's limits are chosen so the chapter's new technique passes on the
worst randomized seed, and the previous chapter's technique fails. This test
checks that with simple controllers written right here, so it runs without the
(unpublished) solutions/ folder.

If this fails after you changed a limit in a chapter.yaml, read §8.1 before
loosening anything: a looser limit usually means a chapter no longer needs the
idea it exists to teach.

The separation check is slow (it grades every chapter): pytest -m slow
The guide check is fast and always runs.
"""

import pytest

from flightlab.grade import grade
from flightlab.scenario.chapter import all_chapters, load_chapter
from flightlab.scenario.criteria import guide_section, pass_criteria_markdown

TRACK_GAINS = (2.0, 2.5, 0.3)   # 1.05 kp, ki, kd: lower gains to stay in the elevator budget; see §8.1

GRADED = [c for c in all_chapters() if c.graded]


@pytest.mark.parametrize("chapter", GRADED, ids=[c.id for c in GRADED])
def test_guide_states_the_actual_pass_criteria(chapter):
    """Students read the limits and ranges in the guide; they must match the grader."""
    assert guide_section(chapter) == pass_criteria_markdown(chapter.id), (
        f"{chapter.guide_path} is out of date with chapter.yaml: "
        "run `python -m flightlab.scenario.criteria`")

# Controllers as source files, so grade() can load them in its worker processes.
TRIM_SRC = """
from flightlab import Command, ControllerBase
class Controller(ControllerBase):
    def update(self, observations, dt):
        return Command(elevator={elevator!r})
"""

PID_SRC = """
from flightlab import Command, ControllerBase
KP, KI, KD, B = {kp!r}, {ki!r}, {kd!r}, {b!r}
class Controller(ControllerBase):
    def reset(self, info):
        self.integral = 0.0
    def update(self, observations, dt):
        ref, theta = observations.ref.theta, observations.sensors.theta
        self.integral += (ref - theta) * dt
        return Command(elevator=-(KP * (B * ref - theta) + KI * self.integral)
                       + KD * observations.sensors.q)
"""


class Ctl:
    """A named controller for the table below."""
    def __init__(self, name, source):
        self.__name__, self.source = name, source

    def write(self, folder):
        path = folder / f"{self.__name__}.py"
        path.write_text(self.source)
        return path


def pid(name, kp, ki=0.0, kd=0.0, b=1.0):
    return Ctl(name, PID_SRC.format(kp=kp, ki=ki, kd=kd, b=b))


# The techniques each chapter builds on, at the gains documented in §8.1.
ZERO = Ctl("zero", TRIM_SRC.format(elevator=0.0))
TRIM = Ctl("trim", TRIM_SRC.format(elevator=0.04 / 1.122))   # -Cm0/Cm_de, nominal model
P = pid("P", 3.0)
P_HIGH = pid("P_high", 8.0)          # far more gain than needed: too much overshoot
PD = pid("PD", 4.0, kd=0.6)
PID = pid("PID", 4.0, 4.0, 0.6)
TRACK = pid("PID_tracking", *TRACK_GAINS)

# (chapter, controller, should it pass?, why)
CASES = [
    ("1.01", ZERO, False, "zero elevator settles nose-up: trim is needed"),
    ("1.01", TRIM, True, "the trim elevator holds level"),
    ("1.02", TRIM, False, "open-loop trim can't follow commands or a different aircraft"),
    ("1.02", P, True, "P control inside the Kp window"),
    ("1.02", P_HIGH, False, "P alone can't have both small error and little overshoot"),
    ("1.03", P, False, "without damping, overshoot is far above 10 %"),
    ("1.03", PD, True, "rate damping removes the overshoot"),
    ("1.04", PD, False, "PD leaves a steady-state error from Cm0"),
    ("1.04", PID, True, "the integrator finds trim, whatever the airplane"),
    ("1.05", PID, False, "1.04's gains use too much elevator on the test card"),
    ("1.05", TRACK, True, "PID retuned to lower gains flies the test card"),
]


@pytest.mark.slow
@pytest.mark.parametrize("chapter_id, controller, should_pass, why", CASES,
                         ids=[f"{c}-{k.__name__}" for c, k, _, _ in CASES])
def test_pass_criteria_separate_the_techniques(tmp_path, chapter_id, controller,
                                               should_pass, why):
    result = grade(load_chapter(chapter_id), controller.write(tmp_path), save_runs=False,
                   echo=lambda *a: None, record_progress=False)
    checks = [(c.label, round(c.value, 2), c.limit) for c in result.checks]
    assert not result.errors, result.errors
    assert result.passed == should_pass, f"{why}: {checks} (see HARNESS_DESIGN.md §8.1)"


# ------------------------------------------------- many-seed robustness
# The grader's few seeded draws plus its named corners are what students are
# graded on. Here the chapter's technique must also pass on many more draws,
# so a limit isn't one that only happens to work for the grader's seeds.
#   FLIGHTLAB_SEEDS=100            how many draws (default 30)
#   FLIGHTLAB_SEEDS_RANDOM=1       a fresh random block of seeds; the first one is
#                                  printed, so FLIGHTLAB_SEEDS_START reproduces it
def _many_seeds():
    import os
    import random
    n = int(os.environ.get("FLIGHTLAB_SEEDS", "30"))
    if "FLIGHTLAB_SEEDS_START" in os.environ:
        start = int(os.environ["FLIGHTLAB_SEEDS_START"])
    elif os.environ.get("FLIGHTLAB_SEEDS_RANDOM"):
        start = random.randrange(10_000, 1_000_000)
    else:
        start = 1001                 # clear of the grader's seeds 1..N
    return range(start, start + n)


PASSING = [(c, k, why) for c, k, should_pass, why in CASES if should_pass and c != "1.01"]


@pytest.mark.slow
@pytest.mark.parametrize("chapter_id, controller, why", PASSING,
                         ids=[f"{c}-{k.__name__}" for c, k, _ in PASSING])
def test_technique_passes_on_many_draws(tmp_path, chapter_id, controller, why):
    seeds = _many_seeds()
    print(f"\n{chapter_id}: seeds {seeds.start}..{seeds.stop - 1} "
          f"(FLIGHTLAB_SEEDS_START={seeds.start} FLIGHTLAB_SEEDS={len(seeds)} to repeat)")
    result = grade(load_chapter(chapter_id), controller.write(tmp_path), save_runs=False,
                   echo=lambda *a: None, record_progress=False, seeds=seeds)
    assert not result.errors, result.errors
    failed = [(c.label, round(c.value, 3), c.limit, c.worst_run) for c in result.checks
              if not c.passed]
    margins = {c.label: f"{c.value / c.limit:.0%} of limit" for c in result.checks if c.limit}
    print(margins)
    assert not failed, f"{why}, but not on every draw: {failed} (see HARNESS_DESIGN.md §8.1)"
