"""Headless grading: run a chapter's scenarios and check the pass criteria."""

import copy
import json
import os
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field

import numpy as np

from flightlab.analysis.metrics import METRICS
from flightlab.loader import load_controller
from flightlab.paths import PROGRESS_FILE, RUNS_DIR
from flightlab.scenario.chapter import Chapter
from flightlab.sim.simulation import ControllerError, Simulation, SimulationError


@dataclass
class CheckResult:
    label: str
    metric: str
    units: str
    limit: float
    kind: str          # "max" or "min"
    value: float
    worst_run: str

    @property
    def passed(self):
        if self.value != self.value:      # NaN
            return False
        return self.value <= self.limit if self.kind == "max" else self.value >= self.limit


@dataclass
class GradeResult:
    chapter: str
    checks: list = field(default_factory=list)
    errors: list = field(default_factory=list)
    run_folder: object = None

    @property
    def passed(self):
        return not self.errors and bool(self.checks) and all(c.passed for c in self.checks)


def sample_scenario(scenario, seed):
    """Draw this seed's randomized conditions: {group: {key: value}}.

    Groups and keys are drawn in sorted order, so a seed always gives the same
    conditions (and adding a key doesn't reshuffle the others' groups).
    """
    sample = {}
    for group in sorted(scenario.get("randomize") or {}):
        rng = np.random.default_rng([seed, sum(map(ord, group))])
        entries = scenario["randomize"][group]
        sample[group] = {key: float(rng.uniform(*entries[key]) if isinstance(entries[key], list)
                                    else entries[key])
                         for key in sorted(entries)}
    return sample


def corner_sample(scenario, corner):
    """A named worst-case draw: each entry is ``low``, ``high`` or ``mid`` of the
    scenario's range (or a number). Anything not named stays nominal."""
    sample = {}
    for group, entries in corner.items():
        if group == "name":
            continue
        for key, end in entries.items():
            bounds = scenario["randomize"][group][key]
            if isinstance(end, str):
                lo, hi = bounds if isinstance(bounds, list) else (bounds, bounds)
                end = {"low": lo, "high": hi, "mid": (lo + hi) / 2}[end]
            sample.setdefault(group, {})[key] = float(end)
    for group in ("gust", "kick"):       # these need all their parts: fill in the middles
        if group in sample:
            for key, bounds in scenario["randomize"][group].items():
                if key not in sample[group]:
                    lo, hi = bounds if isinstance(bounds, list) else (bounds, bounds)
                    sample[group][key] = (lo + hi) / 2
    return sample


def _runs(scenario, seeds=None):
    """(label, seed, sample) for each graded run of a scenario: its seeded draws,
    then its named corners. ``seeds`` overrides which seeds are drawn."""
    if seeds is None or not scenario.get("randomize"):
        seeds = range(1, int(scenario.get("seeds", 1)) + 1)
    for seed in seeds:
        yield f"seed {seed}", seed, sample_scenario(scenario, seed)
    for corner in scenario.get("corners") or []:
        yield f"worst case: {corner['name']}", 0, corner_sample(scenario, corner)


def _scenario_chapter(chapter, scenario, sample):
    """A copy of the chapter with the scenario's overrides and this seed's draw."""
    cfg = copy.deepcopy(chapter.config)
    for key in ("reference", "tunnel", "duration_s", "initial", "plant", "gusts", "kicks"):
        if key in scenario:
            if isinstance(scenario[key], dict) and isinstance(cfg.get(key), dict):
                cfg[key] = {**cfg[key], **scenario[key]}
            else:
                cfg[key] = scenario[key]
    cfg["tunnel"] = {**cfg["tunnel"], **sample.get("tunnel", {})}
    cfg["plant"] = {**cfg["plant"], **sample.get("plant", {}),
                    "aero_scale": {**cfg["plant"].get("aero_scale", {}),
                                   **sample.get("aero_scale", {})}}
    if "gust" in sample:
        cfg["gusts"] = list(cfg["gusts"]) + [sample["gust"]]
    if "kick" in sample:
        kick = sample["kick"]
        cfg["kicks"] = list(cfg["kicks"]) + [{"t_s": kick["t_s"],
                                              "sign": 1.0 if kick["sign"] >= 0 else -1.0}]
    return Chapter(id=chapter.id, title=chapter.title, folder=chapter.folder, config=cfg)


def describe_sample(sample):
    """Short text for a run's random draw, e.g. 'theta0 +2.1 deg, Cm0 x1.12'."""
    parts = []
    for key, value in sample.get("initial", {}).items():
        parts.append(f"start {key.replace('_deg', '')} {value:+.1f} deg" if key.endswith("_deg")
                     else f"start {key} {value:+.2f}")
    tunnel = sample.get("tunnel", {})
    if "airspeed_mps" in tunnel:
        parts.append(f"airspeed {tunnel['airspeed_mps']:.0f} m/s")
    if "flow_angle_deg" in tunnel:
        parts.append(f"flow {tunnel['flow_angle_deg']:+.2f} deg")
    plant = sample.get("plant", {})
    if "tail_efficiency" in plant:
        parts.append(f"tail efficiency x{plant['tail_efficiency']:.2f}")
    if "cg_shift_mac" in plant:
        parts.append(f"CG {plant['cg_shift_mac'] * 100:+.1f} % MAC")
    for key, value in sample.get("aero_scale", {}).items():
        parts.append(f"{key} x{value:.2f}")
    kick = sample.get("kick")
    if kick:
        parts.append(f"kick {'up' if kick['sign'] >= 0 else 'down'} at {kick['t_s']:.1f} s")
    gust = sample.get("gust")
    if gust:
        parts.append(f"gust {gust.get('flow_angle_deg', 0):+.1f} deg at {gust.get('t_s', 0):.1f} s")
    return ", ".join(parts)


class _LoadError(Exception):
    """The controller file couldn't be loaded: the same for every run."""


def _run_one(job):
    """One graded run (in a worker process). Returns (references, log) or raises."""
    sc_chapter, seed, sample, controller_path = job
    try:
        controller = load_controller(controller_path)
    except Exception as exc:
        raise _LoadError(str(exc)) from None
    sim = Simulation(sc_chapter, controller, seed=seed, initial=sample.get("initial"),
                     controller_path=controller_path)
    sim.log.meta["randomized"] = sample
    log = sim.run()
    return sim.references, log


def _run_all(jobs, workers):
    """Run jobs in parallel; yield (result, exception) in order."""
    if workers is None:
        workers = min(len(jobs), os.cpu_count() or 1)
    if workers <= 1 or len(jobs) <= 1:
        for job in jobs:
            try:
                yield _run_one(job), None
            except Exception as exc:
                yield None, exc
        return
    with ProcessPoolExecutor(max_workers=workers) as ex:
        futures = [ex.submit(_run_one, job) for job in jobs]
        for f in futures:
            try:
                yield f.result(), None
            except Exception as exc:
                yield None, exc


def grade(chapter, controller_path, save_runs=True, echo=print, record_progress=True,
          seeds=None, workers=None):
    """Grade a controller file on a chapter.

    Runs are independent, so they go to ``workers`` processes (default: one per
    CPU). ``seeds`` replaces the seeded draws (e.g. many more of them, for
    calibration tests); named corners always run.
    """
    grading = chapter.config.get("grading")
    result = GradeResult(chapter=chapter.id)
    if not grading:
        echo(f"Chapter {chapter.id} has no graded checks. Run it with `flightlab run {chapter.id}`.")
        return result

    stamp = time.strftime("%Y%m%d-%H%M%S")
    folder = RUNS_DIR / f"{stamp}_{chapter.id}_grade"
    result.run_folder = folder if save_runs else None

    planned, jobs = [], []    # (label, slug), (chapter, seed, sample, path)
    for scenario in grading["scenarios"]:
        for which, seed, sample in _runs(scenario, seeds):
            label = f"{scenario['name']} ({which})"
            if sample:
                label += f": {describe_sample(sample)}"
            slug = "".join(ch if ch.isalnum() else "_" for ch in f"{scenario['name']}_{which}".lower())
            planned.append((label, slug))
            jobs.append((_scenario_chapter(chapter, scenario, sample), seed, sample,
                         controller_path))

    echo(f"Grading {chapter.id}: {len(jobs)} runs...")
    runs = []      # (label, references, log)
    for (label, slug), (outcome, exc) in zip(planned, _run_all(jobs, workers)):
        if isinstance(exc, _LoadError):
            result.errors.append(str(exc))       # same for every run: report it once
            break
        if isinstance(exc, (ControllerError, SimulationError)):
            result.errors.append(f"{label}: {exc}")
            continue
        if exc is not None:
            result.errors.append(f"{label}: {type(exc).__name__}: {exc}")
            continue
        references, log = outcome
        if save_runs:
            log.save(folder / slug)
        runs.append((label, references, log))

    for check in grading["checks"]:
        fn, default_label, units = METRICS[check["metric"]]
        kind = "max" if "max" in check else "min"
        limit = float(check[kind])
        signal = check.get("signal", "theta")
        params = {k: v for k, v in check.items()
                  if k not in ("metric", "max", "min", "signal", "label")}
        worst_value, worst_run = None, ""
        for label, references, log in runs:
            value = fn(log, signal, references.get(signal), **params)
            worse = (worst_value is None or
                     (value > worst_value if kind == "max" else value < worst_value))
            if worse:
                worst_value, worst_run = value, label
        result.checks.append(CheckResult(
            label=check.get("label", default_label), metric=check["metric"], units=units,
            limit=limit, kind=kind,
            value=float("nan") if worst_value is None else worst_value, worst_run=worst_run))

    _print_report(chapter, result, len(runs), echo)
    if record_progress:
        _save_progress(chapter.id, result.passed)
    return result


def _print_report(chapter, result, n_runs, echo):
    echo(f"\nChapter {chapter.id}: {chapter.title}")
    echo(f"Ran {n_runs} scenario run(s).\n")
    for err in result.errors:
        echo("  ERROR " + err.replace("\n", "\n        "))
    if result.errors:
        echo("")
    width = max((len(c.label) for c in result.checks), default=0) + 2
    for c in result.checks:
        mark = "PASS" if c.passed else "FAIL"
        op = "<=" if c.kind == "max" else ">="
        echo(f"  [{mark}] {c.label:<{width}} {c.value:8.2f} {c.units:<5} (need {op} {c.limit:g} {c.units})"
             + (f"   worst: {c.worst_run}" if not c.passed and c.worst_run else ""))
    echo("")
    if result.passed:
        echo(f"Chapter {chapter.id} passed!")
    else:
        echo(f"Chapter {chapter.id} not passed yet.")
    if result.run_folder:
        echo(f"Run logs: {result.run_folder}  (replay with `flightlab replay <folder>`)")


def load_progress():
    try:
        with open(PROGRESS_FILE) as f:
            return json.load(f)
    except (FileNotFoundError, json.JSONDecodeError):
        return {}


def _save_progress(chapter_id, passed):
    progress = load_progress()
    entry = progress.get(chapter_id, {})
    entry["passed"] = entry.get("passed", False) or passed
    entry["last_result"] = "pass" if passed else "fail"
    entry["last_graded"] = time.strftime("%Y-%m-%d %H:%M:%S")
    progress[chapter_id] = entry
    with open(PROGRESS_FILE, "w") as f:
        json.dump(progress, f, indent=2, sort_keys=True)
