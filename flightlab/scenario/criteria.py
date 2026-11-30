"""The "Pass criteria" section of each chapter guide, generated from chapter.yaml.

The grader and the guide must never disagree, so the guide's section is
generated, and tests/test_pass_criteria.py fails if a guide is out of date.
After you change a chapter's grading block, regenerate the guides:

    python -m flightlab.scenario.criteria

Why each limit has the value it has: HARNESS_DESIGN.md §8.1.
The wording follows the course's plain-language rules: short sentences, one
term per concept (aircraft, seed, worst case, hold), active voice.
"""

import itertools
import re
import sys

from flightlab.core.rigs import make_rig
from flightlab.grade import corner_sample
from flightlab.models.aircraft import load_aircraft
from flightlab.scenario.chapter import all_chapters, load_chapter
from flightlab.sim.simulation import apply_plant, pitch_derivatives_about_cg

SECTION = re.compile(r"## Pass criteria\n.*?(?=\n## )", re.S)

AERO = {"Cm0": "C_{m_0}", "Cm_alpha": "C_{m_\\alpha}", "Cm_q": "C_{m_q}",
        "Cm_de": "C_{m_{\\delta_e}}"}

# metric -> (name in the grader report, unit, what it means)
CHECKS = {
    "steady_state_error": ("On command: steady-state error", "°",
                           "The average size of the error $`\\theta_{cmd} - \\theta`$ is small."),
    "residual_rate": ("Trimmed: pitch rate", "°/s",
                      "The nose no longer moves up or down."),
    "residual_motion": ("Stable: pitch swing", "°",
                        "The highest θ minus the lowest θ is small: no oscillation and no drift."),
    "overshoot": ("Overshoot", " %",
                  "After each step of 1° or more, how far θ goes past the new "
                  "command, as a percentage of the step."),
    "settling_time": ("Settling time", " s",
                      "After each step of 1° or more into a hold: the time from the step "
                      "until θ stays inside a band around its final value. The band is "
                      "±5 % of the step, and at least ±0.25°. The final value is the "
                      "average θ in the last second of the hold."),
    "rms_error": ("RMS tracking error", "°",
                  "The root-mean-square error over the whole run, after the first second."),
    "max_surface": ("Max elevator used", "°",
                    "The largest elevator deflection during the run."),
}
END_OF_HOLD = ("steady_state_error", "residual_rate", "residual_motion")
PER_STEP = ("overshoot", "settling_time")


def fmt(x):
    return f"{x:g}".replace("-", "−")


def signed(x):
    return fmt(x) if x <= 0 else f"+{x:g}"


def rng(lo, hi, unit=""):
    hi_text = signed(hi) if lo < 0 else fmt(hi)
    return f"{fmt(lo)}{unit} to {hi_text}{unit}"


def _runs(scenario):
    return int(scenario.get("seeds", 1)) + len(scenario.get("corners") or [])


def _intro(cid, scenarios):
    total = sum(_runs(s) for s in scenarios)
    if len(scenarios) == 1:
        s = scenarios[0]
        about = f": {s['about']}." if s.get("about") else "."
        return [f"`flightlab grade {cid}` flies {total} runs of **{s['name']}**{about}", ""]
    lines = [f"`flightlab grade {cid}` flies {total} runs:", ""]
    for s in scenarios:
        about = f": {s['about']}" if s.get("about") else ""
        lines.append(f"- {_runs(s)} runs of **{s['name']}**{about}")
    return lines + [""]


def _coefficients(plant_draw):
    """Pitching-moment coefficients about the CG for one plant draw."""
    ac = load_aircraft()
    apply_plant(ac, {**{k: v for k, v in plant_draw.get("plant", {}).items()},
                     "aero_scale": plant_draw.get("aero_scale", {})})
    return pitch_derivatives_about_cg(ac)


def _coefficient_ranges(r):
    """Lowest and highest of each coefficient over every corner of the plant ranges."""
    ranged = [(g, k, v) for g in ("plant", "aero_scale") for k, v in (r.get(g) or {}).items()
              if isinstance(v, list)]
    seen = {}
    for ends in itertools.product((0, 1), repeat=len(ranged)):
        draw = {}
        for (g, k, v), e in zip(ranged, ends):
            draw.setdefault(g, {})[k] = v[e]
        for name, value in _coefficients(draw).items():
            lo, hi = seen.get(name, (value, value))
            seen[name] = (min(lo, value), max(hi, value))
    return seen


def _cause_text(plant, aero):
    parts = []
    if "tail_efficiency" in plant:
        parts.append(f"tail {plant['tail_efficiency'] * 100 - 100:+g} %")
    if "cg_shift_mac" in plant:
        shift = plant["cg_shift_mac"] * 100
        parts.append(f"CG {abs(shift):g} % {'forward' if shift > 0 else 'aft'}" if shift else "CG –")
    if "Cm0" in aero:
        parts.append(f"$`C_{{m_0}}`$ {aero['Cm0'] * 100 - 100:+g} %")
    return ", ".join(parts).replace("-", "−") or "–"


def _ranges(chapter, scenarios, ac):
    r = scenarios[0].get("randomize") or {}
    init, tunnel = r.get("initial", {}), r.get("tunnel", {})
    plant, aero = r.get("plant", {}), r.get("aero_scale", {})
    gust = next((s["randomize"]["gust"] for s in scenarios
                 if "gust" in (s.get("randomize") or {})), None)
    kick = next((s["randomize"]["kick"] for s in scenarios
                 if "kick" in (s.get("randomize") or {})), None)
    what = "the aircraft and the tunnel" if tunnel else "the aircraft"
    lines = ["### The aircraft changes from run to run", "",
             "A real aircraft never matches its data sheet exactly. So the grader "
             f"changes {what} for each run, within the ranges below.", "",
             "- Use the numbers in `aircraft/trainer.yaml` for your calculations. "
             "They are the middle of each range.",
             "- Make sure that your controller works across the whole range.",
             "- Your controller can't see the values that the grader chose.", "",
             "| What changes | Range | Middle (`trainer.yaml`) |", "|---|---|---|"]
    if "theta_deg" in init:
        lines.append(f"| Starting pitch angle | {rng(*init['theta_deg'], unit='°')} "
                     f"| {fmt(chapter.config['initial']['theta_deg'])}° (the chapter's start) |")
    if "airspeed_mps" in tunnel:
        lines.append(f"| Airspeed | {rng(*tunnel['airspeed_mps'])} m/s "
                     f"| {fmt(chapter.config['tunnel']['airspeed_mps'])} m/s |")
    if "flow_angle_deg" in tunnel:
        lines.append(f"| Flow angle (constant for the run) | "
                     f"{rng(*tunnel['flow_angle_deg'], unit='°')} "
                     f"| {fmt(chapter.config['tunnel']['flow_angle_deg'])}° |")
    if "tail_efficiency" in plant:
        lo, hi = plant["tail_efficiency"]
        lines.append(f"| How well the horizontal tail works | {fmt(lo * 100)} % to {fmt(hi * 100)} % "
                     "of the data sheet | 100 % |")
    if "cg_shift_mac" in plant:
        lo, hi = plant["cg_shift_mac"]
        lines.append(f"| Center of gravity (CG) position | {fmt(abs(lo) * 100)} % of the mean "
                     f"chord aft to {fmt(hi * 100)} % forward | as in the data sheet |")
    for key, (lo, hi) in aero.items():
        lines.append(f"| $`{AERO.get(key, key)}`$ alone (from the wing shape; "
                     "no other coefficient changes) | "
                     f"{fmt(round((lo - 1) * 100))} % to {signed(round((hi - 1) * 100))} % "
                     f"| {fmt(getattr(ac.aero, key))} |")
    if kick:
        rig = make_rig(chapter.config["rig"])
        lines.append(f"| Kick (kick runs only) | a pitching moment of {rig.kick_moment:g} N·m "
                     f"for {rig.kick_duration:g} s, nose-up or nose-down, at "
                     f"{rng(*kick['t_s'])} s | no kick |")
    if gust:
        lines.append(f"| Gust (gust runs only) | a smooth rise and fall in flow angle, "
                     f"{rng(*gust['flow_angle_deg'], unit='°')} at its peak, "
                     f"{rng(*gust['duration_s'])} s long, starting at "
                     f"{rng(*gust['t_s'])} s | no gust |")
    lines.append("")
    if plant or aero:
        nominal = _coefficients({})
        why = []
        if "tail_efficiency" in plant:
            tail, total = ac.tail.Cm_alpha, ac.aero.Cm_alpha
            lo, hi = plant["tail_efficiency"]
            swing = round(abs(tail / total) * (hi - lo) / 2 * 100)
            why.append("The horizontal tail makes the aircraft stable, produces its pitch "
                       "damping, and carries the elevator. So a tail that works less well "
                       "weakens all three together. The tail's share of "
                       "$`C_{m_\\alpha}`$ is larger than the whole $`C_{m_\\alpha}`$, because "
                       "the wing alone makes the aircraft less stable. So a "
                       f"{fmt(round((hi - lo) / 2 * 100))} % change in the tail moves "
                       f"$`C_{{m_\\alpha}}`$ by about {swing} %.")
        if "cg_shift_mac" in plant:
            why.append("A CG further forward makes the aircraft more stable and changes its trim.")
        why.append("Together, these changes give the aircraft these pitching-moment "
                   "coefficients:")
        lines += [" ".join(why), "",
                  "| Coefficient | Smallest size | Largest size | `trainer.yaml` |", "|---|---|---|---|"]
        for name, (lo, hi) in _coefficient_ranges(r).items():
            a, b = sorted((lo, hi), key=abs)
            lines.append(f"| $`{AERO[name]}`$ | {fmt(round(a, 3))} | {fmt(round(b, 3))} "
                         f"| {fmt(round(nominal[name], 3))} |")
        lines.append("")
    return lines


def _worst_cases(scenarios, ac):
    seeded = sum(int(s.get("seeds", 1)) for s in scenarios)
    cases = [(s, c) for s in scenarios for c in s.get("corners") or []]
    if not cases:
        return [f"The grader picks the values for all {seeded} runs at random. Each run "
                "has a **seed** number, and the same seed always gives the same values.", ""]
    rows = []
    for s, c in cases:
        drawn = corner_sample(s, c)
        tunnel, coeffs = drawn.get("tunnel", {}), _coefficients(drawn)
        g, k = drawn.get("gust"), drawn.get("kick")
        rows.append({
            "Worst case": (c["name"][:1].upper() + c["name"][1:]).replace("C_m0", "$`C_{m_0}`$"),
            "Run": s["name"],
            "Airspeed": f"{fmt(tunnel['airspeed_mps'])} m/s" if "airspeed_mps" in tunnel else None,
            "Flow angle": f"{signed(tunnel['flow_angle_deg'])}°" if "flow_angle_deg" in tunnel else None,
            "Changes": _cause_text(drawn.get("plant", {}), drawn.get("aero_scale", {})),
            "$`C_{m_0}`$": fmt(round(coeffs["Cm0"], 3)),
            "$`C_{m_\\alpha}`$": fmt(round(coeffs["Cm_alpha"], 3)),
            "$`C_{m_q}`$": fmt(round(coeffs["Cm_q"], 3)),
            "$`C_{m_{\\delta_e}}`$": fmt(round(coeffs["Cm_de"], 3)),
            "Gust": f"{signed(g['flow_angle_deg'])}°" if g else None,
            "Kick": ("nose-up" if k["sign"] >= 0 else "nose-down") + f" at {fmt(k['t_s'])} s" if k else None,
        })
    # Show only the columns some worst case sets; a dash marks the rest
    columns = [col for col in rows[0] if any(r[col] is not None for r in rows)]
    lines = [f"The grader picks the values for {seeded} of the runs at random. Each of these "
             "runs has a **seed** number, and the same seed always gives the same values.", "",
             f"The other {len(cases)} runs are **worst cases**: fixed combinations at the ends "
             "of the ranges, where controllers do worst. The worst cases start at the "
             "chapter's starting pitch angle. A dash means the middle value, or no kick.", "",
             "| " + " | ".join(columns) + " |", "|" + "---|" * len(columns)]
    for r in rows:
        lines.append("| " + " | ".join(r[col] or "–" for col in columns) + " |")
    return lines + [""]


def _check_rows(metrics, checks):
    rows = ["| Check | Need | Meaning |", "|---|---|---|"]
    for m in metrics:
        name, unit, meaning = CHECKS[m]
        rows.append(f"| {checks[m].get('label', name)} | ≤ {fmt(checks[m]['max'])}{unit} "
                    f"| {meaning} |")
    return rows


def _checks(grading):
    checks = {c["metric"]: c for c in grading["checks"]}
    unknown = set(checks) - set(CHECKS)
    if unknown:
        raise ValueError(f"criteria.CHECKS has no wording for {sorted(unknown)}")
    lines = ["### What the grader checks", "",
             "A **hold** is a stretch of at least 3 s where the commanded pitch stays the "
             "same. In the last second of every hold, the aircraft must meet these checks:", ""]
    lines += _check_rows([m for m in END_OF_HOLD if m in checks], checks)
    others = [m for m in checks if m not in END_OF_HOLD]
    if others:
        step = any(m in PER_STEP for m in others)
        run = any(m not in PER_STEP for m in others)
        what = " and ".join(w for w, on in (("each step", step), ("the whole run", run)) if on)
        lines += ["", f"The grader also checks {what}:", ""]
        lines += _check_rows(others, checks)
    lines += ["", "Each check uses the worst value from all the runs.", "",
              "### If a check fails", "",
              "1. Read the grader's report. It names the run with the worst value, and the "
              "values that the grader chose for that run.",
              "2. Replay that run with `flightlab replay <folder>`. The grader prints the "
              "folder at the end of the report."]
    return lines


def pass_criteria_markdown(cid):
    """The guide's "## Pass criteria" section for a chapter, from its chapter.yaml."""
    chapter = load_chapter(cid)
    grading = chapter.config["grading"]
    scenarios = grading["scenarios"]
    ac = load_aircraft(chapter.config["aircraft"])
    lines = ["## Pass criteria", ""] + _intro(cid, scenarios)
    randomize = scenarios[0].get("randomize") or {}
    if set(randomize) <= {"initial"}:
        lo, hi = randomize.get("initial", {}).get("theta_deg", (0, 0))
        lines += ["The aircraft and the tunnel stay the same in every run. Only the starting "
                  f"pitch angle changes, from {rng(lo, hi, '°')}. A constant trim elevator has "
                  "exactly one correct value, and in this chapter you find it. From 1.02 on, "
                  "the aircraft also changes from run to run.", ""]
    else:
        lines += _ranges(chapter, scenarios, ac) + _worst_cases(scenarios, ac)
    lines += _checks(grading)
    return "\n".join(lines) + "\n"


def guide_section(chapter):
    """The section as it currently stands in the chapter's guide (or None)."""
    m = SECTION.search(chapter.guide_path.read_text())
    return m.group(0) if m else None


def main(argv=None):
    stale = 0
    for ch in all_chapters():
        if not ch.graded:
            continue
        text = ch.guide_path.read_text()
        new = SECTION.sub(lambda m: pass_criteria_markdown(ch.id), text, count=1)
        if new != text:
            ch.guide_path.write_text(new)
            stale += 1
            print(f"updated {ch.guide_path}")
    if not stale:
        print("all guides up to date")


if __name__ == "__main__":
    main(sys.argv[1:])
