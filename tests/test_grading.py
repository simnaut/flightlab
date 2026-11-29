"""Randomized grading: per-seed conditions, plant uncertainty, gusts, residual checks."""

import math

import numpy as np
import pytest

from flightlab import Command, ControllerBase
from flightlab.analysis.metrics import residual_motion, residual_rate
from flightlab.grade import _scenario_chapter, describe_sample, sample_scenario
from flightlab.scenario.chapter import load_chapter, load_chapter_file
from flightlab.scenario.reference import Schedule
from flightlab.scenario.tunnel import Tunnel
from flightlab.sim.simulation import Simulation

DEG = math.pi / 180

SCENARIO = {
    "name": "test",
    "randomize": {
        "initial": {"theta_deg": [-3, 3]},
        "tunnel": {"airspeed_mps": [50, 60], "flow_angle_deg": 0.25},
        "aero_scale": {"Cm0": [0.75, 1.25]},
        "gust": {"t_s": [3, 5], "duration_s": 1.0, "flow_angle_deg": [-3, 3]},
    },
}


def test_sample_is_reproducible_and_in_range():
    a, b = sample_scenario(SCENARIO, 1), sample_scenario(SCENARIO, 1)
    assert a == b
    assert a != sample_scenario(SCENARIO, 2)
    for seed in range(1, 20):
        s = sample_scenario(SCENARIO, seed)
        assert -3 <= s["initial"]["theta_deg"] <= 3
        assert 50 <= s["tunnel"]["airspeed_mps"] <= 60
        assert s["tunnel"]["flow_angle_deg"] == 0.25            # fixed value
        assert 0.75 <= s["aero_scale"]["Cm0"] <= 1.25
        assert s["gust"]["duration_s"] == 1.0
    assert "Cm0 x" in describe_sample(a) and "airspeed" in describe_sample(a)


def test_aero_scale_changes_only_the_true_plant():
    ch = load_chapter("1.02")
    sample = {"aero_scale": {"Cm0": 1.2}, "tunnel": {"airspeed_mps": 52.0}}
    sim = Simulation(_scenario_chapter(ch, SCENARIO, sample))
    assert sim.ac.aero.Cm0 == pytest.approx(0.04 * 1.2)
    assert sim.tunnel.default[0] == 52.0
    assert Simulation(ch).ac.aero.Cm0 == pytest.approx(0.04)   # chapter itself untouched
    assert not hasattr(sim.info(), "aero")                      # the controller can't peek


def test_unknown_aero_coefficient_is_rejected():
    ch = load_chapter("1.02")
    with pytest.raises(ValueError, match="Cm_zero"):
        Simulation(_scenario_chapter(ch, SCENARIO, {"aero_scale": {"Cm_zero": 1.1}}))


def test_gust_is_a_one_minus_cosine_bump():
    tunnel = Tunnel(55, 0.0, gusts=[{"t_s": 2.0, "duration_s": 1.0, "flow_angle_deg": 3.0}])
    assert tunnel.value(1.99)[1] == 0.0
    assert tunnel.value(2.5)[1] == pytest.approx(3.0 * DEG)
    assert tunnel.value(3.01)[1] == 0.0
    tunnel.set_target(2.5, 40.0, 1.0 * DEG, smooth=False)       # live changes add on top
    assert tunnel.value(2.5)[1] == pytest.approx(4.0 * DEG)
    assert tunnel.target == (40.0, 1.0 * DEG)


def test_open_loop_trim_rides_out_a_gust_but_not_a_new_plant():
    """Why the grader varies the plant: a constant trim can't adapt to it."""
    class Trim(ControllerBase):
        def update(self, observations, dt):
            return Command(elevator=0.04 / 1.122)

    ch = load_chapter("1.01")
    gust = {"gust": {"t_s": 3.0, "duration_s": 1.0, "flow_angle_deg": 3.0}}
    log = Simulation(_scenario_chapter(ch, {}, gust), Trim()).run()
    assert abs(log["theta"][-1]) < 0.05 * DEG
    log = Simulation(_scenario_chapter(ch, {}, {"aero_scale": {"Cm0": 1.25}}), Trim()).run()
    assert abs(log["theta"][-1]) > 0.5 * DEG


def test_residual_checks_see_rotation_and_swinging():
    t = np.linspace(0, 10, 1001)
    sched = Schedule([[0, 0]])
    still = {"t": t, "theta": np.full_like(t, 0.01), "q": np.zeros_like(t)}
    w = 2 * math.pi                                          # 1 s period: one full swing per END_S
    swing = {"t": t, "theta": 1 * DEG * np.sin(w * t), "q": w * DEG * np.cos(w * t)}
    assert residual_rate(still, "theta", sched) == 0.0
    assert residual_motion(still, "theta", sched) == 0.0
    doublet = Schedule([[0, 0], [2, 0], [2, 5], [4, 5], [4, -5], [6, -5], [6, 0]])
    legs = {k: v[t <= 8] for k, v in swing.items()}          # only 2 s legs: no holds to check
    assert residual_rate(legs, "theta", doublet) == 0.0
    assert residual_rate(swing, "theta", sched) == pytest.approx(w, rel=1e-3)
    assert residual_motion(swing, "theta", sched) == pytest.approx(2.0, rel=1e-2)


@pytest.mark.parametrize("randomize, match", [
    ({"aircraft": {"Cm0": [1, 2]}}, "unknown randomize group"),
    ({"plant": {"Cm0": [1, 2]}}, "no 'Cm0'"),
    ({"tunnel": {"speed": [1, 2]}}, "no 'speed'"),
    ({"initial": {"theta_deg": [5, -5]}}, r"\[low, high\]"),
    ({"gust": {"t_s": [1, 2]}}, "needs all of"),
])
def test_bad_randomize_is_rejected(tmp_path, randomize, match):
    import yaml
    path = tmp_path / "9.99_test" / "chapter.yaml"
    path.parent.mkdir()
    path.write_text(yaml.safe_dump({"id": "9.99", "grading": {
        "scenarios": [{"name": "x", "randomize": randomize}],
        "checks": [{"metric": "steady_state_error", "max": 1}]}}))
    with pytest.raises(ValueError, match=match):
        load_chapter_file(path)


def test_corners_resolve_to_range_ends_and_run_after_the_seeds():
    from flightlab.grade import _runs, corner_sample
    scenario = {**SCENARIO, "seeds": 2, "corners": [
        {"name": "weak elevator", "aero_scale": {"Cm0": "high"}, "tunnel": {"airspeed_mps": "low"}},
        {"name": "big gust", "gust": {"flow_angle_deg": "high"}}]}
    assert corner_sample(scenario, scenario["corners"][0]) == {
        "aero_scale": {"Cm0": 1.25}, "tunnel": {"airspeed_mps": 50.0}}
    gust = corner_sample(scenario, scenario["corners"][1])["gust"]
    assert gust == {"flow_angle_deg": 3.0, "t_s": 4.0, "duration_s": 1.0}   # rest: middle
    labels = [label for label, _, _ in _runs(scenario)]
    assert labels == ["seed 1", "seed 2", "worst case: weak elevator", "worst case: big gust"]
    labels = [label for label, _, _ in _runs(scenario, seeds=range(100, 103))]
    assert labels[:3] == ["seed 100", "seed 101", "seed 102"] and len(labels) == 5


@pytest.mark.parametrize("corner, match", [
    ({"aero_scale": {"Cm0": "high"}}, "needs a name"),
    ({"name": "x", "aero_scale": {"Cm_q": "high"}}, "doesn't randomize"),
    ({"name": "x", "aero_scale": {"Cm0": "highest"}}, "low, high, mid"),
])
def test_bad_corner_is_rejected(tmp_path, corner, match):
    import yaml
    path = tmp_path / "9.99_test" / "chapter.yaml"
    path.parent.mkdir()
    path.write_text(yaml.safe_dump({"id": "9.99", "grading": {
        "scenarios": [{"name": "x", "randomize": {"aero_scale": {"Cm0": [0.8, 1.2]}},
                       "corners": [corner]}],
        "checks": [{"metric": "steady_state_error", "max": 1}]}}))
    with pytest.raises(ValueError, match=match):
        load_chapter_file(path)


def test_tail_efficiency_moves_the_tail_terms_together():
    from flightlab.models.aircraft import load_aircraft
    from flightlab.sim.simulation import apply_plant
    nominal, weak = load_aircraft(), load_aircraft()
    apply_plant(weak, {"tail_efficiency": 0.9})
    for name, share in vars(nominal.tail).items():
        assert getattr(weak.aero, name) == pytest.approx(getattr(nominal.aero, name) - 0.1 * share)
    # Weaker tail: less stable, less damping, less elevator power, all at once
    assert abs(weak.aero.Cm_alpha) < abs(nominal.aero.Cm_alpha)
    assert abs(weak.aero.Cm_q) < abs(nominal.aero.Cm_q)
    assert abs(weak.aero.Cm_de) < abs(nominal.aero.Cm_de)
    assert weak.aero.Cm0 == nominal.aero.Cm0                   # not a tail term


@pytest.mark.parametrize("plant", [{"cg_shift_mac": 0.03}, {"cg_shift_mac": -0.03},
                                   {"cg_shift_mac": -0.03, "tail_efficiency": 1.1}])
def test_cg_shift_acts_through_the_dynamics(plant):
    """pitch_derivatives_about_cg (what the guides quote) matches the simulated moment."""
    from flightlab.core.dynamics import Environment, evaluate
    from flightlab.core.state import IDX, initial_state
    from flightlab.models.aircraft import load_aircraft
    from flightlab.models.mass import mass_properties
    from flightlab.sim.simulation import apply_plant, pitch_derivatives_about_cg

    ac = load_aircraft()
    apply_plant(ac, plant)

    def cm(theta=0.0, de=0.0, v=55.0):
        x = initial_state(ac, theta=theta)
        x[IDX.de] = de
        env = Environment(rho=1.225)
        env.air_velocity_ned = np.array([v, 0.0, 0.0])
        xdot, _ = evaluate(x, np.zeros(5), ac, env)
        iyy = mass_properties(ac, x[IDX.m_fuel])[2][1, 1]
        return xdot[IDX.q] * iyy / (0.5 * 1.225 * v * v * ac.geometry.S * ac.geometry.c)

    d, h = pitch_derivatives_about_cg(ac), 0.5 * DEG
    assert cm() == pytest.approx(d["Cm0"], abs=1e-4)
    assert (cm(theta=h) - cm(theta=-h)) / (2 * h) == pytest.approx(d["Cm_alpha"], rel=0.01)
    assert (cm(de=h) - cm(de=-h)) / (2 * h) == pytest.approx(d["Cm_de"], rel=0.01)
    forward = plant["cg_shift_mac"] > 0                        # CG forward: more stable
    assert (d["Cm_alpha"] < load_aircraft().aero.Cm_alpha - 0.05) == forward


def test_scripted_kick_is_part_of_the_scenario():
    ch = load_chapter("1.02")
    draw = {"kick": {"t_s": 2.0, "sign": -0.3}}               # negative draw: nose-down
    sim = Simulation(_scenario_chapter(ch, {}, draw))
    sim.run(3.0)
    kicks = [e for e in sim.log.events if e["kind"] == "kick"]
    assert len(kicks) == 1 and kicks[0]["t"] == pytest.approx(2.0, abs=sim.dt)
    assert kicks[0]["sign"] == -1.0 and kicks[0]["scripted"] is True
    assert sim.log.meta["sandbox"] is False                    # unlike a kick from the viewer
    t, q = sim.log["t"], sim.log["q"]
    assert q[(t > 2.0) & (t < 2.3)].min() < -10 * DEG           # it really pushed the nose down
