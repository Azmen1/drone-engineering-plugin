"""Verification checks for fixed-wing/QuadPlane (Phase 4) and RF link budget (Phase 5)."""

from __future__ import annotations

import importlib.util
import json
import math
import re
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any

from .common import ROOT, parse_strict_json, run_cmd


def check_fixed_wing_vtol() -> None:
    py = [sys.executable, "-B"]
    fw_script = str(ROOT / "skills/fixed-wing-vtol/scripts/fixed_wing_vtol.py")
    neg_zero_re = re.compile(r"-0\.0+(?:e[+-]?\d+)?\b", flags=re.IGNORECASE)

    def parse_strict(raw: str, label: str = "json") -> dict[str, Any]:
        return parse_strict_json(raw, label)

    # FW1: Closed-form analytical identities & stall-limit flags
    ratio_3_14 = 3.0 ** 0.25
    fw_ex_raw = run_cmd([*py, fw_script, "example", "--preset", "fixed_wing_mapping"]).stdout
    qp_ex_raw = run_cmd([*py, fw_script, "example", "--preset", "quadplane_mapping"]).stdout
    fw_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "fixed_wing_mapping", "--json"]).stdout, "FW1_fw")
    qp_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--json"]).stdout, "FW1_qp")
    for label, res in (("fw", fw_res), ("qp", qp_res)):
        a = res["aerodynamics"]
        exp_cl_r = math.sqrt(a["cd0_eff"] / a["induced_k"])
        exp_cl_e = math.sqrt(3.0 * a["cd0_eff"] / a["induced_k"])
        exp_ld_max = 1.0 / (2.0 * math.sqrt(a["induced_k"] * a["cd0_eff"]))
        assert abs(a["cl_range"] - exp_cl_r) / exp_cl_r < 1e-4, (label, a["cl_range"], exp_cl_r)
        assert abs(a["cl_endurance"] - exp_cl_e) / exp_cl_e < 1e-4, (label, a["cl_endurance"], exp_cl_e)
        assert abs(a["ld_max"] - exp_ld_max) / exp_ld_max < 1e-4, (label, a["ld_max"], exp_ld_max)
        assert abs(a["ratio_v_ld_max_to_v_min_power"] - ratio_3_14) / ratio_3_14 < 1e-4, label
        assert abs(a["ratio_v_carson_to_v_ld_max"] - ratio_3_14) / ratio_3_14 < 1e-4, label
    assert fw_res["aerodynamics"]["min_power_stall_limited"] is False
    assert qp_res["aerodynamics"]["min_power_stall_limited"] is True

    # FW2: Paired comparison Fixed-Wing vs QuadPlane (same mass/wing/pack)
    cmp_proc = run_cmd([*py, fw_script, "compare", "--preset", "quadplane_mapping", "--json"])
    assert cmp_proc.returncode == 0, cmp_proc.stderr
    cmp_res = parse_strict(cmp_proc.stdout, "FW2")
    fw_c, qp_c = cmp_res["fixed_wing"], cmp_res["quadplane"]
    assert qp_c["aerodynamics"]["cd0_eff"] > fw_c["aerodynamics"]["cd0_eff"]
    assert qp_c["aerodynamics"]["ld_max"] < fw_c["aerodynamics"]["ld_max"]
    assert qp_c["aerodynamics"]["cruise"]["ld"] < fw_c["aerodynamics"]["cruise"]["ld"]
    assert qp_c["aerodynamics"]["cruise"]["p_elec_total_w"] > fw_c["aerodynamics"]["cruise"]["p_elec_total_w"]
    assert fw_c["energy_budget"]["phases_wh"]["hover_wh"] == 0.0
    assert fw_c["energy_budget"]["phases_wh"]["transition_wh"] == 0.0
    assert qp_c["energy_budget"]["phases_wh"]["hover_wh"] > 0.0
    assert qp_c["energy_budget"]["phases_wh"]["transition_wh"] > 0.0
    assert qp_c["energy_budget"]["max_range_km"] < fw_c["energy_budget"]["max_range_km"]
    assert qp_c["energy_budget"]["max_cruise_time_min"] < fw_c["energy_budget"]["max_cruise_time_min"]

    # Wave 4 (P2-04): explicit --hover-time-s 0 --transition-time-s 0 must NOT be overwritten
    for pr in ("quadplane_mapping", "fixed_wing_mapping"):
        cmp0_p = run_cmd([*py, fw_script, "compare", "--preset", pr, "--hover-time-s", "0", "--transition-time-s", "0", "--json"])
        assert cmp0_p.returncode == 0, cmp0_p.stderr
        cmp0 = parse_strict(cmp0_p.stdout, f"W4_P2_04_{pr}")
        assert cmp0["quadplane"]["energy_budget"]["phases_wh"]["hover_wh"] == 0.0, (pr, cmp0["quadplane"]["energy_budget"]["phases_wh"])
        assert cmp0["quadplane"]["energy_budget"]["phases_wh"]["transition_wh"] == 0.0, (pr, cmp0["quadplane"]["energy_budget"]["phases_wh"])
    cmp_fw_def = parse_strict(run_cmd([*py, fw_script, "compare", "--preset", "fixed_wing_mapping", "--json"]).stdout, "W4_P2_04_fw_def")
    assert cmp_fw_def["quadplane"]["energy_budget"]["phases_wh"]["hover_wh"] > 0.0
    assert cmp_fw_def["quadplane"]["energy_budget"]["phases_wh"]["transition_wh"] > 0.0

    # Wave 4 (P3-01): SM=-0.00% must format without negative sign
    sm_neg0_p = run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--x-cg-m", "0.101001", "--x-np-m", "0.101", "--json"])
    assert sm_neg0_p.returncode == 0, sm_neg0_p.stderr
    parse_strict(sm_neg0_p.stdout, "W4_P3_01_sm")

    # FW3: Benchmark QuadPlane (5.75 kg / 2.394 m class) + autopilot params & ROC
    assert qp_res["verdict"] == "PASS", qp_res
    assert qp_res["feasible"] is True
    qpa = qp_res["aerodynamics"]
    qpc = qpa["cruise"]
    qpp = qp_res["autopilot_params"]
    qp_blk = qp_res["quadplane"]
    eas_fac = math.sqrt(qp_res["environment"]["rho_kg_m3"] / 1.225)
    assert qpp["airspeed_convention"] == "EAS_CAS_m_s"
    assert 8.0 <= qpa["v_stall_ms"] <= 14.0, qpa["v_stall_ms"]
    assert qpc["airspeed_ms"] >= 1.25 * qpa["v_stall_ms"]
    assert qpp["px4"]["VT_ARSP_TRANS"] >= round(1.20 * qpa["v_stall_ms"] * eas_fac, 2)
    assert qpp["px4"]["FW_AIRSPD_MIN"] <= qpp["px4"]["VT_ARSP_BLEND"] <= qpp["px4"]["VT_ARSP_TRANS"]
    assert qpa["v_stall_ms"] * eas_fac < qpp["ardupilot"]["Q_ASSIST_SPEED"] < qpp["px4"]["VT_ARSP_TRANS"]
    assert qpp["ardupilot"]["Q_ENABLE"] == 1
    assert abs(qpp["ardupilot"]["AIRSPEED_CRUISE"] - round(qpc["airspeed_ms"] * eas_fac, 2)) < 1e-6
    assert qpp["ardupilot"]["Q_TRANSITION_MS"] == 5000, qpp["ardupilot"]
    assert qpp["ardupilot"]["Q_TRANS_FAIL"] > 15.0

    # D-08: 3000 m altitude EAS/CAS conversion & D-21: Q_ASSIST_SPEED > AIRSPEED_CRUISE -> REDESIGN
    fw_3k = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--altitude-m", "3000", "--json"]).stdout, "D08_3k")
    eas_3k = math.sqrt(fw_3k["environment"]["rho_kg_m3"] / 1.225)
    assert fw_3k["autopilot_params"]["airspeed_convention"] == "EAS_CAS_m_s"
    assert abs(fw_3k["autopilot_params"]["px4"]["FW_AIRSPD_STALL"] - round(fw_3k["aerodynamics"]["v_stall_ms"] * eas_3k, 2)) < 1e-6
    qa_bad = json.loads(qp_ex_raw)
    qa_bad["quadplane"]["q_assist_factor"] = 1.80
    qa_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(qa_bad)).stdout, "D21_qa")
    assert qa_res["verdict"] == "REDESIGN" and qa_res["feasible"] is False, qa_res
    assert qp_blk["twr_hover"] >= 1.8
    exp_roc = (
        qp_res["cruise_power_check"]["p_prop_elec_max_w"] * qpc["eta_cruise_total"] - qpc["p_aero_w"]
    ) / qp_res["geometry"]["weight_n"]
    assert abs(qp_res["cruise_power_check"]["est_climb_rate_ms"] - exp_roc) < 1e-5
    for key in ("cd0_clean", "oswald_e", "cl_max", "delta_cd0_boom", "delta_cd0_lift_rotors", "ld_sensitivity_delta"):
        assert key in qp_res["assumptions_provenance"], key

    # FW4: Windmilling drag ordering (Mathur & Atkins arXiv:2301.12316)
    state_results = {}
    for st in ("stopped_aligned", "stopped_random", "windmilling"):
        sp = run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--lift-rotor-state", st, "--json"])
        assert sp.returncode == 0, sp.stderr
        state_results[st] = parse_strict(sp.stdout, f"FW4_{st}")
    al, rn, wm = state_results["stopped_aligned"], state_results["stopped_random"], state_results["windmilling"]
    assert al["aerodynamics"]["cd0_eff"] < rn["aerodynamics"]["cd0_eff"] < wm["aerodynamics"]["cd0_eff"]
    assert al["aerodynamics"]["cruise"]["p_elec_total_w"] < rn["aerodynamics"]["cruise"]["p_elec_total_w"] < wm["aerodynamics"]["cruise"]["p_elec_total_w"]
    assert al["aerodynamics"]["ld_max"] > rn["aerodynamics"]["ld_max"] > wm["aerodynamics"]["ld_max"]
    assert al["energy_budget"]["max_range_km"] > rn["energy_budget"]["max_range_km"] > wm["energy_budget"]["max_range_km"]
    assert any("windmilling" in w.lower() and "2301.12316" in w for w in wm["warnings"]), wm["warnings"]

    # FW5: +/-4 L/D sensitivity band & layouts (Westcott et al. arXiv:2609.07665) + clamp
    band = qp_blk["ld_sensitivity_band"]
    assert abs(band["ld_pessimistic"] - max(1.0, qpc["ld"] - 4.0)) < 1e-6
    assert abs(band["ld_optimistic"] - (qpc["ld"] + 4.0)) < 1e-6
    assert band["p_elec_cruise_pessimistic_w"] > band["p_elec_cruise_nominal_w"] > band["p_elec_cruise_optimistic_w"]
    assert band["max_range_km_pessimistic"] < band["max_range_km_nominal"] < band["max_range_km_optimistic"]

    furu_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--lift-rotor-layout", "furu_short_boom", "--json"]).stdout, "FW5_furu")
    assert any("cyclic" in w.lower() and "2609.07665" in w for w in furu_res["warnings"]), furu_res["warnings"]
    inv_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--lift-rotor-layout", "rear_inverted", "--json"]).stdout, "FW5_inv")
    assert any("-4 l/d" in w.lower() and "2609.07665" in w for w in inv_res["warnings"]), inv_res["warnings"]

    low_ld_cfg = json.loads(qp_ex_raw)
    low_ld_cfg["aerodynamics"]["cd0_clean"] = 0.25
    low_ld_cfg["quadplane"]["delta_cd0_boom"] = 0.08
    low_ld_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(low_ld_cfg)).stdout, "FW5_clamp")
    low_band = low_ld_res["quadplane"]["ld_sensitivity_band"]
    assert low_band["ld_pessimistic"] == 1.0 and low_band["ld_pessimistic_clamped"] is True

    # FW6: Exact 4-phase energy conservation across modes & reserve_mode
    def assert_energy_conserved(res: dict[str, Any], label: str) -> None:
        eb = res["energy_budget"]
        ph = eb["phases_wh"]
        s_phases = ph["hover_wh"] + ph["transition_wh"] + ph["cruise_wh"] + ph["reserve_wh"]
        assert abs(s_phases - eb["mission_total_wh"]) < 1e-6, (label, s_phases, eb["mission_total_wh"])
        assert abs((s_phases + eb["energy_margin_wh"]) - eb["pack_energy_usable_wh"]) < 1e-6, (label, s_phases, eb)
        pct_sum = sum(eb["phases_pct_of_mission"].values())
        assert abs(pct_sum - 100.0) < 1e-4, (label, pct_sum)

    for preset in ("fixed_wing_mapping", "quadplane_mapping"):
        base_raw = fw_ex_raw if preset == "fixed_wing_mapping" else qp_ex_raw
        for rmode in ("fraction", "time"):
            for target_spec in ({}, {"cruise_time_min": 20.0}, {"target_range_km": 15.0}):
                c6 = json.loads(base_raw)
                c6["mission"]["reserve_mode"] = rmode
                if rmode == "time":
                    c6["mission"]["reserve_cruise_min"] = 5.0
                    c6["mission"]["reserve_hover_s"] = 20.0 if preset == "quadplane_mapping" else 0.0
                c6["mission"].update(target_spec)
                r6 = parse_strict(
                    run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(c6)).stdout,
                    f"FW6_{preset}_{rmode}",
                )
                assert_energy_conserved(r6, f"{preset}_{rmode}_{target_spec}")

    over_res = parse_strict(
        run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--cruise-time-min", "200", "--json"]).stdout,
        "FW6_over",
    )
    assert over_res["verdict"] == "REDESIGN" and over_res["energy_budget"]["energy_margin_wh"] < 0.0
    assert_energy_conserved(over_res, "FW6_over")

    # FW7: Viability, safety, C-rate, headwind>=V_cruise, SM, V_ht/V_vt, low Re
    qp_minp = parse_strict(
        run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--cruise-mode", "min_power", "--json"]).stdout,
        "FW7_minp",
    )
    assert qp_minp["aerodynamics"]["min_power_stall_limited"] is True
    assert qp_minp["verdict"] == "REDESIGN" and qp_minp["feasible"] is False

    sm_low = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "fixed_wing_mapping", "--x-cg-m", "0.088", "--x-np-m", "0.095", "--json"]).stdout, "FW7_sm_low")
    assert any("5%" in w for w in sm_low["warnings"]), sm_low["warnings"]
    sm_hi = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "fixed_wing_mapping", "--x-cg-m", "0.030", "--x-np-m", "0.095", "--json"]).stdout, "FW7_sm_hi")
    assert any("20%" in w for w in sm_hi["warnings"]), sm_hi["warnings"]
    sm_neg = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "fixed_wing_mapping", "--x-cg-m", "0.105", "--x-np-m", "0.095", "--json"]).stdout, "FW7_sm_neg")
    assert sm_neg["verdict"] == "REDESIGN"

    low_twr_cfg = json.loads(qp_ex_raw)
    low_twr_cfg["quadplane"]["max_thrust_per_lift_motor_n"] = 18.0
    assert parse_strict(run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(low_twr_cfg)).stdout, "FW7_twr")["verdict"] == "REDESIGN"

    low_pwr_cfg = json.loads(fw_ex_raw)
    low_pwr_cfg["cruise_propulsion"]["max_elec_power_w"] = 40.0
    assert parse_strict(run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(low_pwr_cfg)).stdout, "FW7_pwr")["verdict"] == "REDESIGN"

    # Battery c_rating_cont: hover fail -> REDESIGN; trans-only exceed -> CAUTION
    c_fail_cfg = json.loads(qp_ex_raw)
    c_fail_cfg["battery"]["c_rating_cont"] = 2.0
    c_fail_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(c_fail_cfg)).stdout, "FW7_cfail")
    assert c_fail_res["verdict"] == "REDESIGN" and c_fail_res["energy_budget"]["c_rates"]["status"] == "FAIL"

    c_warn_cfg = json.loads(qp_ex_raw)
    c_warn_cfg["battery"]["c_rating_cont"] = 3.2
    c_warn_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(c_warn_cfg)).stdout, "FW7_cwarn")
    assert c_warn_res["verdict"] == "CAUTION" and c_warn_res["energy_budget"]["c_rates"]["status"] == "CAUTION"

    # Headwind >= V_cruise edge case (no NaN/Inf, micro-detail cruise_wh=0 & planned_cruise_time_min=0)
    hw_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--headwind-ms", "20", "--json"]).stdout, "FW7_hw")
    assert hw_res["aerodynamics"]["cruise"]["groundspeed_ms"] == 0.0
    assert hw_res["energy_budget"]["max_range_km"] == 0.0
    hw_tgt = parse_strict(
        run_cmd([*py, fw_script, "analyze", "--preset", "quadplane_mapping", "--headwind-ms", "20", "--target-range-km", "10", "--json"]).stdout,
        "FW7_hwtgt",
    )
    assert hw_tgt["verdict"] == "REDESIGN"
    assert hw_tgt["energy_budget"]["phases_wh"]["cruise_wh"] == 0.0
    assert hw_tgt["energy_budget"]["planned_cruise_time_min"] == 0.0
    assert_energy_conserved(hw_tgt, "FW7_hwtgt")

    # Low Reynolds & out-of-range tail volumes
    re_cfg = json.loads(fw_ex_raw)
    re_cfg["airframe"]["wingspan_m"] = 0.80
    re_cfg["airframe"]["wing_area_m2"] = 0.06
    re_cfg["airframe"]["mass_kg"] = 0.50
    re_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(re_cfg)).stdout, "FW7_re")
    assert re_res["aerodynamics"]["cruise"]["low_reynolds_warning"] is True
    assert re_res["stability"]["empennage_status"] == "OUT_OF_RANGE"

    # FW8: speed-sweep, ISA altitude scaling, and headwind invariance of L/D
    sw_proc = run_cmd([*py, fw_script, "speed-sweep", "--preset", "fixed_wing_mapping", "--v-min-ms", "8", "--v-max-ms", "22", "--step-ms", "0.5", "--json"])
    assert sw_proc.returncode == 0, sw_proc.stderr
    sw_res = parse_strict(sw_proc.stdout, "FW8_sw")
    rs = sw_res["reference_speeds_ms"]
    assert abs(sw_res["sweep_extrema"]["min_p_aero_row"]["airspeed_ms"] - rs["v_min_power_ms"]) <= 0.6
    assert abs(sw_res["sweep_extrema"]["max_ld_row"]["airspeed_ms"] - rs["v_ld_max_ms"]) <= 0.6

    alt_res = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "fixed_wing_mapping", "--altitude-m", "2500", "--json"]).stdout, "FW8_alt")
    rho_ratio = alt_res["environment"]["rho_kg_m3"] / fw_res["environment"]["rho_kg_m3"]
    exp_stall_ratio = 1.0 / math.sqrt(rho_ratio)
    act_stall_ratio = alt_res["aerodynamics"]["v_stall_ms"] / fw_res["aerodynamics"]["v_stall_ms"]
    assert abs(act_stall_ratio - exp_stall_ratio) < 1e-4

    hw5 = parse_strict(run_cmd([*py, fw_script, "analyze", "--preset", "fixed_wing_mapping", "--headwind-ms", "5", "--json"]).stdout, "FW8_hw5")
    assert abs(hw5["aerodynamics"]["cruise"]["ld"] - fw_res["aerodynamics"]["cruise"]["ld"]) < 1e-9
    assert hw5["energy_budget"]["max_range_km"] < fw_res["energy_budget"]["max_range_km"]

    # FW9: Pipe example | analyze --config - --json and text formatting sanity
    pipe_proc = run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=qp_ex_raw)
    assert pipe_proc.returncode == 0, pipe_proc.stderr
    parse_strict(pipe_proc.stdout, "FW9_pipe")
    for sub_args in (
        ["analyze", "--preset", "quadplane_mapping"],
        ["speed-sweep", "--preset", "fixed_wing_mapping", "--step-ms", "2"],
        ["compare", "--preset", "quadplane_mapping"],
    ):
        tp = run_cmd([*py, fw_script, *sub_args])
        assert tp.returncode == 0, (sub_args, tp.stderr)
        assert "None" not in tp.stdout
        assert not neg_zero_re.search(tp.stdout), f"Negative zero in text output for {sub_args}"
        assert not re.search(r"\b(?:nan|inf|infinity)\b", tp.stdout, flags=re.IGNORECASE), sub_args

    # FW10: Clean error rejection (exit 2, Error: in stderr, no Traceback)
    bad_nan_json = qp_ex_raw.replace('"mass_kg": 5.75', '"mass_kg": NaN')
    bad_conflict_json = json.loads(qp_ex_raw)
    bad_conflict_json["mission"]["cruise_time_min"] = 30.0
    bad_conflict_json["mission"]["target_range_km"] = 20.0
    bad_geom_json = json.loads(fw_ex_raw)
    bad_geom_json["airframe"]["aspect_ratio"] = 12.0
    bad_c_json = json.loads(fw_ex_raw)
    bad_c_json["battery"]["c_rating_cont"] = 0.0

    bad_cases: list[tuple[list[str], str | None]] = [
        (["analyze", "--preset", "quadplane_mapping", "--architecture", "tilt_rotor"], None),
        (["analyze", "--preset", "quadplane_mapping", "--architecture", "tailsitter"], None),
        (["analyze", "--preset", "quadplane_mapping", "--architecture", "unknown_arch"], None),
        (["analyze", "--preset", "fixed_wing_mapping", "--aspect-ratio", "0"], None),
        (["analyze", "--preset", "fixed_wing_mapping", "--oswald-e", "0"], None),
        (["analyze", "--preset", "fixed_wing_mapping", "--oswald-e", "1.2"], None),
        (["analyze", "--preset", "fixed_wing_mapping", "--cd0-clean", "0"], None),
        (["analyze", "--preset", "fixed_wing_mapping", "--cl-max", "-1"], None),
        (["analyze", "--preset", "fixed_wing_mapping", "--mass-kg", "0"], None),
        (["analyze", "--preset", "quadplane_mapping", "--delta-cd0-boom", "-0.01"], None),
        (["analyze", "--preset", "quadplane_mapping", "--ld-sensitivity-delta", "-1"], None),
        (["analyze", "--preset", "quadplane_mapping", "--cruise-time-min", "30", "--target-range-km", "20"], None),
        (["analyze", "--preset", "quadplane_mapping", "--mass-kg", "nan"], None),
        (["analyze", "--preset", "quadplane_mapping", "--headwind-ms", "inf"], None),
        (["analyze", "--config", "/nonexistent/fw.json"], None),
        (["analyze", "--config", "-"], bad_nan_json),
        (["analyze", "--config", "-"], "[]"),
        (["analyze", "--config", "-"], json.dumps(bad_conflict_json)),
        (["analyze", "--config", "-"], json.dumps(bad_geom_json)),
        (["analyze", "--config", "-"], json.dumps(bad_c_json)),
        # Wave 1 regressions (P0-10, P1-21: underflow & text-mode non-finite leak)
        (["analyze", "--cruise-speed-ms", "1e-200"], None),
        (["analyze", "--cruise-speed-ms", "1e-160"], None),
        (["speed-sweep", "--v-min-ms", "1e-200", "--v-max-ms", "1e-200"], None),
        (["analyze", "--wingspan-m", "1e200", "--wing-area-m2", "1.0"], None),
    ]
    for bad_args, stdin_data in bad_cases:
        bp = run_cmd([*py, fw_script, *bad_args], stdin_text=stdin_data)
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (
            bad_args, bp.returncode, bp.stderr
        )

    # Wave 3 regression (D-03 / Decision #2): unified local OAT ISA density parity < 1e-12 across all 4 engines
    def _load_mod(name: str, path: str) -> Any:
        sp = importlib.util.spec_from_file_location(name, path)
        assert sp is not None and sp.loader is not None
        m = importlib.util.module_from_spec(sp)
        sp.loader.exec_module(m)
        return m

    sim_s = str(ROOT / "skills/uav-flight-physics-sim/scripts/uav_physics_sim.py")
    bo_s = str(ROOT / "skills/powertrain-budget/scripts/battery_opt.py")
    pt_s = str(ROOT / "skills/powertrain-budget/scripts/powertrain_calc.py")
    m_fw = _load_mod("_w3_fw", fw_script)
    m_sim = _load_mod("_w3_sim", sim_s)
    m_bo = _load_mod("_w3_bo", bo_s)
    m_pt = _load_mod("_w3_pt", pt_s)

    for alt_m, temp_c, mode_t, exp_local_c, exp_dev_c in (
        (3000.0, None, "local_oat_c", -4.5, 0.0),
        (3000.0, -4.5, "local_oat_c", -4.5, 0.0),
        (3000.0, 15.5, "local_oat_c", 15.5, 20.0),
        (3000.0, 35.0, "sea_level_isa_ref", 15.5, 20.0),
    ):
        fw_isa = m_fw._compute_isa(alt_m, temp_c, temp_c_mode=mode_t)
        r_fw = fw_isa["rho_kg_m3"]
        r_sim = m_sim.isa_air_density(alt_m, temp_c, temp_c_mode=mode_t)
        r_bo = m_bo.isa_air_density(alt_m, temp_c, temp_c_mode=mode_t)
        r_pt, _ = m_pt.isa_atmosphere(alt_m, temp_c, temp_c_mode=mode_t)
        for label_r, val_r in (("sim", r_sim), ("bo", r_bo), ("pt", r_pt)):
            assert abs(r_fw - val_r) < 1e-12, (alt_m, temp_c, mode_t, label_r, r_fw, val_r)
        assert abs(fw_isa["temp_local_c"] - exp_local_c) < 1e-9, (alt_m, temp_c, mode_t, fw_isa)
        assert abs(fw_isa["isa_deviation_c"] - exp_dev_c) < 1e-9, (alt_m, temp_c, mode_t, fw_isa)
        assert fw_isa["temp_c_convention"] == mode_t, fw_isa

        # CLI JSON cross-check across all 4 scripts
        fw_in_cfg = json.loads(fw_ex_raw)
        fw_in_cfg["environment"].update({"altitude_m": alt_m, "temp_c": temp_c, "temp_c_mode": mode_t})
        fw_cli = parse_strict(
            run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(fw_in_cfg)).stdout,
            f"W3_fw_{alt_m}_{temp_c}_{mode_t}",
        )["environment"]
        assert abs(fw_cli["temp_local_c"] - exp_local_c) < 1e-9, fw_cli
        assert abs(fw_cli["isa_deviation_c"] - exp_dev_c) < 1e-9, fw_cli
        assert fw_cli["temp_c_convention"] == mode_t, fw_cli

        sim_cfg_isa = m_sim.get_preset("quad")
        sim_cfg_isa["environment"].update({"altitude_m": alt_m, "temp_c": temp_c, "temp_c_mode": mode_t})
        sim_cli_rho = json.loads(run_cmd([*py, sim_s, "trim", "--config", "-", "--json"], stdin_text=json.dumps(sim_cfg_isa)).stdout)["environment"]["rho_kg_m3"]

        bo_cfg_isa = json.loads(run_cmd([*py, bo_s, "example"]).stdout)
        bo_cfg_isa["environment"].update({"altitude_m": alt_m, "temp_c": temp_c, "temp_c_mode": mode_t})
        bo_cli_rho = json.loads(run_cmd([*py, bo_s, "evaluate", "--config", "-", "--json"], stdin_text=json.dumps(bo_cfg_isa)).stdout)["environment"]["rho_kg_m3"]

        pt_cfg_isa = json.loads(run_cmd([*py, pt_s, "--example"]).stdout)
        pt_cfg_isa.setdefault("environment", {}).update({"altitude_m": alt_m, "temp_c": temp_c, "temp_c_mode": mode_t})
        pt_cli_rho = json.loads(run_cmd([*py, pt_s, "--config", "-", "--json"], stdin_text=json.dumps(pt_cfg_isa)).stdout)["environment"]["rho_kg_m3"]

        for label_c, cli_rho in (("sim", sim_cli_rho), ("bo", bo_cli_rho), ("pt", pt_cli_rho)):
            assert abs(fw_cli["rho_kg_m3"] - cli_rho) < 1e-4, (alt_m, temp_c, mode_t, label_c, fw_cli["rho_kg_m3"], cli_rho)

    # Confirm (3000, 15.5) local_oat_c == (3000, 35.0) sea_level_isa_ref to < 1e-12
    rho_local = m_fw._compute_isa(3000.0, 15.5, temp_c_mode="local_oat_c")["rho_kg_m3"]
    rho_legacy = m_fw._compute_isa(3000.0, 35.0, temp_c_mode="sea_level_isa_ref")["rho_kg_m3"]
    assert abs(rho_local - rho_legacy) < 1e-12, (rho_local, rho_legacy)

    # Wave 2 regression (P1-04): reject hover/transition override < avionics_power_w
    for ov_key in ("hover_power_elec_override_w", "transition_power_elec_override_w"):
        ov_bad = json.loads(qp_ex_raw)
        ov_bad["quadplane"][ov_key] = 5.0
        bp = run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(ov_bad))
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (ov_key, bp.returncode, bp.stderr)

    for ov_val in (15.0, 600.0):
        ov_ok = json.loads(qp_ex_raw)
        ov_ok["quadplane"]["hover_power_elec_override_w"] = ov_val
        op = run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(ov_ok))
        assert op.returncode == 0, (ov_val, op.stderr)
        ores = parse_strict(op.stdout, f"W2_ov_{ov_val}")
        assert ores["quadplane"]["p_elec_transition_w"] >= 0.0, ores["quadplane"]
        assert ores["energy_budget"]["phases_wh"]["transition_wh"] >= 0.0, ores["energy_budget"]
        assert ores["energy_budget"]["currents_a"]["transition_a"] >= 0.0, ores["energy_budget"]


def check_rf_link_budget() -> None:
    py = [sys.executable, "-B"]
    rf_script = str(ROOT / "skills/rf-link-budget/scripts/rf_link_calc.py")
    neg_zero_re = re.compile(r"-0\.0+(?:e[+-]?\d+)?\b", flags=re.IGNORECASE)

    def parse_strict(raw: str, label: str = "json") -> dict[str, Any]:
        return parse_strict_json(raw, label)

    # RF1: Analytical FSPL identities (ITU-R P.525) & +6.0206 dB per doubling
    def run_json(args: list[str], label: str, stdin_text: str | None = None) -> dict[str, Any]:
        proc = run_cmd([*py, rf_script, *args], stdin_text=stdin_text)
        assert proc.returncode == 0, f"{label} failed ({proc.returncode}): {proc.stderr}"
        return parse_strict(proc.stdout, label)

    r915 = run_json(["analyze", "--freq-mhz", "915", "--distance-km", "1", "--json"], "RF1_915")
    r2400 = run_json(["analyze", "--freq-mhz", "2400", "--distance-km", "1", "--json"], "RF1_2400")
    r915_2k = run_json(["analyze", "--freq-mhz", "915", "--distance-km", "2", "--json"], "RF1_915_2k")
    r1830 = run_json(["analyze", "--freq-mhz", "1830", "--distance-km", "1", "--json"], "RF1_1830")
    fr_schema = run_json(["fresnel", "--freq-mhz", "2400", "--distance-km", "2", "--d1-km", "1", "--json"], "W4_P3_02_fresnel")
    assert fr_schema.get("schema_version") == "1.0", fr_schema
    # Wave 4 (P3-01): near-zero negative warning values must not emit "-0.00 dB" / "-0.00 dBm"
    run_json(["analyze", "--preset", "elrs_915_50hz", "--tx-power-dbm", "20", "--tx-gain-dbi", "10.001", "--tx-cable-loss-db", "0", "--tx-conn-loss-db", "0", "--eirp-limit-dbm", "30", "--region", "fcc", "--json"], "W4_P3_01_rf_eirp")
    assert abs(r915["link_budget"]["fspl_db"] - 91.68) <= 0.05, r915["link_budget"]["fspl_db"]
    assert abs(r2400["link_budget"]["fspl_db"] - 100.05) <= 0.05, r2400["link_budget"]["fspl_db"]
    expected_double = 20.0 * math.log10(2.0)
    assert abs((r915_2k["link_budget"]["fspl_db"] - r915["link_budget"]["fspl_db"]) - expected_double) < 1e-6
    assert abs((r1830["link_budget"]["fspl_db"] - r915["link_budget"]["fspl_db"]) - expected_double) < 1e-6

    # RF2: 1st Fresnel zone, 60% clearance, k=4/3 horizon, obstacles & h_tx==0 ground grazing
    fr24 = run_json(
        ["fresnel", "--freq-mhz", "2400", "--distance-km", "2", "--d1-km", "1", "--tx-height-m", "2", "--rx-height-m", "120", "--json"],
        "RF2_fr24",
    )
    assert abs(fr24["f1_eval_m"] - 7.90296) < 0.02, fr24["f1_eval_m"]
    assert abs(fr24["fresnel_req_eval_m"] - 4.74178) < 0.02, fr24["fresnel_req_eval_m"]
    fr96 = run_json(
        ["fresnel", "--freq-mhz", "9600", "--distance-km", "2", "--d1-km", "1", "--tx-height-m", "2", "--rx-height-m", "120", "--json"],
        "RF2_fr96",
    )
    assert abs((fr96["f1_eval_m"] / fr24["f1_eval_m"]) - 0.5) < 1e-9

    r_eff = (4.0 / 3.0) * 6_371_000.0
    exp_bulge = (1000.0 * 1000.0) / (2.0 * r_eff)
    exp_horizon = (math.sqrt(2.0 * r_eff * 2.0) + math.sqrt(2.0 * r_eff * 120.0)) / 1000.0
    assert abs(fr24["earth_bulge_eval_m"] - exp_bulge) < 1e-6
    assert abs(fr24["radio_horizon_km"] - exp_horizon) < 1e-6

    an_marg = run_json(
        ["analyze", "--preset", "elrs_915_50hz", "--distance-km", "2", "--tx-height-m", "10", "--rx-height-m", "10", "--obstacle-distance-km", "1", "--obstacle-height-m", "5", "--json"],
        "RF2_marg",
    )
    assert an_marg["fresnel"]["clearance_status"] == "MARGINAL" and an_marg["verdict"] == "CAUTION", an_marg["fresnel"]

    an_blk = run_json(
        ["analyze", "--preset", "elrs_915_50hz", "--distance-km", "2", "--tx-height-m", "10", "--rx-height-m", "10", "--obstacle-distance-km", "1", "--obstacle-height-m", "12", "--json"],
        "RF2_blk",
    )
    assert an_blk["fresnel"]["clearance_status"] == "BLOCKED" and an_blk["verdict"] == "REDESIGN" and an_blk["feasible"] is False

    an_hor = run_json(
        ["analyze", "--preset", "elrs_915_50hz", "--distance-km", "60", "--tx-height-m", "2", "--rx-height-m", "10", "--json"],
        "RF2_hor",
    )
    assert an_hor["fresnel"]["horizon_status"] == "BEYOND_HORIZON" and an_hor["verdict"] == "REDESIGN"

    # Ground grazing edge case: h_tx == 0.0 -> grazing_warning=True & clearance_fraction=0.0 (no ZeroDivisionError)
    an_g0 = run_json(
        ["analyze", "--preset", "elrs_915_50hz", "--distance-km", "2", "--tx-height-m", "0", "--rx-height-m", "120", "--json"],
        "RF2_g0",
    )
    gg = an_g0["fresnel"]["ground_grazing_check"]
    assert gg["grazing_warning"] is True and gg["clearance_fraction"] == 0.0 and gg["f1_m"] == 0.0
    assert an_g0["verdict"] == "CAUTION"

    # RF3: Exact range <-> margin inversion (atm=0, atm>0, and extreme MAPL dynamic bracketing)
    base_inv = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--json"], "RF3_base")
    d_tgt = base_inv["link_budget"]["max_range_target_km"]
    d_zero = base_inv["link_budget"]["max_range_zero_margin_km"]
    re_tgt = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", f"{d_tgt:.12f}", "--json"], "RF3_re_tgt")
    re_zero = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", f"{d_zero:.12f}", "--json"], "RF3_re_zero")
    assert abs(re_tgt["link_budget"]["fade_margin_db"] - 20.0) < 1e-6
    assert abs(re_zero["link_budget"]["fade_margin_db"] - 0.0) < 1e-6

    atm_inv = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--atm-loss-db-per-km", "0.25", "--json"], "RF3_atm")
    d_atm = atm_inv["link_budget"]["max_range_target_km"]
    assert d_atm < d_tgt
    re_atm = run_json(
        ["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--atm-loss-db-per-km", "0.25", "--distance-km", f"{d_atm:.12f}", "--json"],
        "RF3_re_atm",
    )
    assert abs(re_atm["link_budget"]["fade_margin_db"] - 20.0) < 1e-6

    # Extreme MAPL with atmospheric attenuation (exercises dynamic bisection bracketing)
    ext_inv = run_json(
        ["analyze", "--preset", "elrs_915_50hz", "--tx-power-dbm", "60", "--rx-sensitivity-dbm", "-180", "--atm-loss-db-per-km", "0.5", "--json"],
        "RF3_ext",
    )
    d_ext = ext_inv["link_budget"]["max_range_target_km"]
    re_ext = run_json(
        ["analyze", "--preset", "elrs_915_50hz", "--tx-power-dbm", "60", "--rx-sensitivity-dbm", "-180", "--atm-loss-db-per-km", "0.5", "--distance-km", f"{d_ext:.12f}", "--json"],
        "RF3_re_ext",
    )
    assert abs(re_ext["link_budget"]["fade_margin_db"] - 20.0) < 1e-6

    # RF4: Profiles provenance, regression OK/MARGINAL/FAIL, and thermal noise (with vs without NF)
    profs = run_json(["profiles", "--json"], "RF4_profs")
    pmap = {p["profile_id"]: p for p in profs["profiles"]}
    expected_ids = {
        "elrs_915_50hz",
        "elrs_2400_50hz",
        "pmddl2450_4mhz_bpsk",
        "doodle_rm2450",
        "crossfire_915",
        "rfd900x",
        "dji_o3_5800",
    }
    assert set(pmap.keys()) == expected_ids, pmap.keys()
    for pid in ("elrs_915_50hz", "elrs_2400_50hz", "pmddl2450_4mhz_bpsk"):
        assert pmap[pid]["provenance"]["rx_sensitivity_dbm"]["status"] == "verified_reference"
    for pid in ("doodle_rm2450", "crossfire_915", "rfd900x", "dji_o3_5800"):
        assert pmap[pid]["provenance"]["rx_sensitivity_dbm"]["status"] == "initial_estimate_verify_datasheet"

    elrs_ok = run_json(["analyze", "--preset", "elrs_915_50hz", "--distance-km", "10", "--rx-height-m", "200", "--json"], "RF4_elrs_ok")
    assert elrs_ok["link_budget"]["margin_status"] == "OK" and elrs_ok["verdict"] == "PASS"
    elrs_fail = run_json(["analyze", "--preset", "elrs_915_50hz", "--distance-km", "30", "--tx-power-dbm", "-10", "--rx-height-m", "200", "--json"], "RF4_elrs_fail")
    assert elrs_fail["link_budget"]["margin_status"] == "FAIL" and elrs_fail["link_budget"]["link_closes"] is False and elrs_fail["verdict"] == "REDESIGN"

    pm_ok = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--json"], "RF4_pm_ok")
    assert pm_ok["link_budget"]["margin_status"] == "OK" and pm_ok["verdict"] == "PASS"
    pm_marg = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "8", "--json"], "RF4_pm_marg")
    assert pm_marg["link_budget"]["margin_status"] == "MARGINAL" and pm_marg["verdict"] == "CAUTION"
    pm_fail = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "15", "--json"], "RF4_pm_fail")
    assert pm_fail["link_budget"]["margin_status"] == "FAIL" and pm_fail["verdict"] == "REDESIGN"

    tn_no_nf = pm_ok["thermal_noise"]
    assert abs(tn_no_nf["ktb_noise_floor_dbm"] - (-107.95)) < 0.05, tn_no_nf
    assert tn_no_nf["effective_noise_floor_dbm"] is None and tn_no_nf["snr_effective_db"] is None
    pm_nf = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--rx-noise-figure-db", "4.0", "--json"], "RF4_pm_nf")
    tn_nf = pm_nf["thermal_noise"]
    assert abs(tn_nf["effective_noise_floor_dbm"] - (tn_nf["ktb_noise_floor_dbm"] + 4.0)) < 1e-9
    assert abs(tn_nf["snr_effective_db"] - (tn_nf["snr_vs_ktb_db"] - 4.0)) < 1e-9

    # RF5: Sensitivity to TX power, gain, losses, polarization, and urban multipath margin
    p_base = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--json"], "RF5_base")
    p_tx3 = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--tx-power-dbm", "33", "--json"], "RF5_tx3")
    p_g3 = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--tx-gain-dbi", "5", "--json"], "RF5_g3")
    p_l2 = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--misc-env-loss-db", "2", "--json"], "RF5_l2")
    assert abs((p_tx3["link_budget"]["eirp_dbm"] - p_base["link_budget"]["eirp_dbm"]) - 3.0) < 1e-9
    assert abs((p_g3["link_budget"]["fade_margin_db"] - p_base["link_budget"]["fade_margin_db"]) - 3.0) < 1e-9
    assert abs((p_l2["link_budget"]["fade_margin_db"] - p_base["link_budget"]["fade_margin_db"]) + 2.0) < 1e-9

    p_lc = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--polarization-mode", "linear_circular", "--json"], "RF5_lc")
    assert abs(p_lc["link_budget"]["polarization_loss_db"] - 10.0 * math.log10(2.0)) < 1e-9
    p_ang = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--polarization-mode", "linear_angle", "--polarization-angle-deg", "60", "--json"], "RF5_ang")
    assert abs(p_ang["link_budget"]["polarization_loss_db"] - 20.0 * math.log10(2.0)) < 1e-9

    p_urb = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "4", "--environment", "urban", "--json"], "RF5_urb")
    assert 20.0 <= p_urb["link_budget"]["fade_margin_db"] < 25.0
    assert p_urb["verdict"] == "CAUTION" and any("1707.04621" in w for w in p_urb["warnings"])

    # RF6: Regulatory EIRP advisories & out-of-ISM frequency handling
    reg_ce = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--region", "ce", "--json"], "RF6_ce")
    assert reg_ce["regulatory"]["exceeds_reference_limit"] is True and reg_ce["verdict"] == "CAUTION"
    reg_fcc_hi = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--region", "fcc", "--tx-gain-dbi", "10", "--json"], "RF6_fcc_hi")
    assert reg_fcc_hi["regulatory"]["exceeds_reference_limit"] is True and reg_fcc_hi["verdict"] == "CAUTION"
    reg_cust = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--distance-km", "5", "--eirp-limit-dbm", "28", "--json"], "RF6_cust")
    assert reg_cust["regulatory"]["exceeds_reference_limit"] is True and reg_cust["regulatory"]["reference_eirp_limit_dbm"] == 28.0
    reg_non_ism = run_json(["analyze", "--preset", "pmddl2450_4mhz_bpsk", "--freq-mhz", "1250", "--distance-km", "5", "--region", "fcc", "--json"], "RF6_non_ism")
    assert reg_non_ism["regulatory"]["ism_band_matched"] is None
    assert reg_non_ism["regulatory"]["reference_eirp_limit_dbm"] is None
    assert reg_non_ism["regulatory"]["exceeds_reference_limit"] is False
    assert any("outside the built-in" in w for w in reg_non_ism["warnings"])

    # RF7: range-sweep monotonicity, example | analyze pipe, and clean text output
    sw = run_json(["range-sweep", "--preset", "pmddl2450_4mhz_bpsk", "--d-min-km", "1", "--d-max-km", "20", "--steps", "10", "--json"], "RF7_sw")
    rows = sw["rows"]
    assert len(rows) == 10
    for i in range(1, len(rows)):
        assert rows[i]["fspl_db"] > rows[i - 1]["fspl_db"]
        assert rows[i]["rx_power_dbm"] < rows[i - 1]["rx_power_dbm"]
        assert rows[i]["fade_margin_db"] < rows[i - 1]["fade_margin_db"]
        assert rows[i]["f1_mid_m"] > rows[i - 1]["f1_mid_m"]

    # Wave 2 regression (P1-05): obstacle beyond current sweep distance must not block short links
    sw_obs = run_json(
        [
            "range-sweep", "--preset", "pmddl2450_4mhz_bpsk",
            "--distance-km", "10", "--obstacle-distance-km", "5", "--obstacle-height-m", "150",
            "--d-min-km", "1", "--d-max-km", "10", "--steps", "10", "--json",
        ],
        "W2_RF_obs",
    )
    obs_rows = sw_obs["rows"]
    assert obs_rows[0]["distance_km"] == 1.0 and obs_rows[0]["verdict"] == "PASS", obs_rows[0]
    for row in obs_rows:
        if row["distance_km"] <= 5.0:
            assert row["clearance_eval_fraction"] > 0.6, row
            assert row["clearance_status"] == "OK", row
            assert row["verdict"] != "REDESIGN", row
        else:
            assert row["clearance_status"] == "BLOCKED", row
            assert row["verdict"] == "REDESIGN", row

    ex_proc = run_cmd([*py, rf_script, "example", "--preset", "dji_o3_5800"])
    assert ex_proc.returncode == 0, ex_proc.stderr
    run_json(["analyze", "--config", "-", "--json"], "RF7_pipe", stdin_text=ex_proc.stdout)

    for sub_args in (
        ["profiles"],
        ["analyze", "--preset", "pmddl2450_4mhz_bpsk"],
        ["range-sweep", "--preset", "pmddl2450_4mhz_bpsk", "--steps", "5"],
        ["fresnel", "--freq-mhz", "2400", "--distance-km", "2"],
        ["coexistence", "--tx-freq-mhz", "1250", "--tx2-freq-mhz", "915", "--separation-m", "0.15"],
    ):
        tp = run_cmd([*py, rf_script, *sub_args])
        assert tp.returncode == 0, (sub_args, tp.stderr)
        assert "None" not in tp.stdout
        assert not neg_zero_re.search(tp.stdout), f"Negative zero in text output for {sub_args}"
        assert not re.search(r"\b(?:nan|inf|infinity)\b", tp.stdout, flags=re.IGNORECASE), sub_args

    # RF8: Coexistence (2nd harmonic, IMD3, pure IMD2, near-field, thresholds & checklist)
    co_h2 = run_json(["coexistence", "--tx-freq-mhz", "787.7", "--tx-power-dbm", "27", "--separation-m", "0.2", "--json"], "RF8_h2")
    assert co_h2["verdict"] == "REDESIGN"
    assert any(c["kind"] == "harmonic_2" and c["gnss_band"] == "L1" for c in co_h2["spectral_collisions"])

    co_imd3 = run_json(["coexistence", "--tx-freq-mhz", "1250", "--tx2-freq-mhz", "915", "--tx-power-dbm", "27", "--separation-m", "0.2", "--json"], "RF8_imd3")
    assert co_imd3["verdict"] == "REDESIGN"
    assert any(c["kind"] == "imd3" and c["gnss_band"] == "L1" and abs(c["product_freq_mhz"] - 1585.0) < 1e-6 for c in co_imd3["spectral_collisions"])
    assert any(c["kind"] == "fundamental" and c["gnss_band"] == "L2" for c in co_imd3["spectral_collisions"])

    co_imd2 = run_json(["coexistence", "--tx-freq-mhz", "2480", "--tx2-freq-mhz", "915", "--tx-power-dbm", "20", "--separation-m", "0.5", "--json"], "RF8_imd2")
    assert co_imd2["verdict"] == "REDESIGN"
    assert any(c["kind"] == "imd2" and c["gnss_band"] == "L1" and abs(c["product_freq_mhz"] - 1565.0) < 1e-6 for c in co_imd2["spectral_collisions"])
    assert all(c["kind"] == "imd2" for c in co_imd2["spectral_collisions"])

    co_nf = run_json(["coexistence", "--tx-freq-mhz", "915", "--tx-power-dbm", "20", "--separation-m", "0.02", "--json"], "RF8_nf")
    assert co_nf["near_field"]["near_field_warning"] is True
    chk_blob = " ".join(co_nf["checklist"])
    assert "UBX-MON-RF" in chk_blob and "PESD0402-140" in chk_blob

    co_jam = run_json(
        ["coexistence", "--tx-freq-mhz", "2450", "--tx-power-dbm", "30", "--separation-m", "0.2", "--spurious-rejection-db", "30", "--gnss-jam-threshold-dbm", "-130", "--json"],
        "RF8_jam",
    )
    assert co_jam["verdict"] == "REDESIGN" and co_jam["coupling"]["inband_desense_margin_db"] < 0.0

    # RF9: Clean exit-2 rejection for invalid CLI and JSON inputs
    bad_nan_json = ex_proc.stdout.replace("5800.0", "NaN", 1)
    bad_cases: list[tuple[list[str], str | None]] = [
        (["analyze", "--freq-mhz", "0"], None),
        (["analyze", "--distance-km", "-1"], None),
        (["analyze", "--distance-km", "5", "--obstacle-distance-km", "5"], None),
        (["analyze", "--distance-km", "5", "--obstacle-distance-km", "0"], None),
        (["analyze", "--tx-cable-loss-db", "-0.5"], None),
        (["analyze", "--rx-conn-loss-db", "-1"], None),
        (["analyze", "--polarization-mode", "linear_angle", "--polarization-angle-deg", "85"], None),
        (["analyze", "--polarization-mode", "linear_angle", "--polarization-angle-deg", "-5"], None),
        (["analyze", "--polarization-mode", "matched", "--polarization-loss-db", "1.0"], None),
        (["analyze", "--polarization-mode", "custom"], None),
        (["analyze", "--earth-k-factor", "0"], None),
        (["analyze", "--min-fresnel-clearance", "0"], None),
        (["analyze", "--min-fresnel-clearance", "1.2"], None),
        (["analyze", "--min-margin-db", "25", "--target-margin-db", "20"], None),
        (["analyze", "--bandwidth-hz", "0"], None),
        (["analyze", "--tx-height-m", "-1"], None),
        (["analyze", "--freq-mhz", "nan"], None),
        (["analyze", "--distance-km", "inf"], None),
        (["analyze", "--preset", "elrs_915_50hz", "--config", "-"], ex_proc.stdout),
        (["analyze", "--preset", "unknown_radio"], None),
        (["analyze", "--config", "/nonexistent/rf.json"], None),
        (["analyze", "--config", "-"], bad_nan_json),
        (["analyze", "--config", "-"], "[]"),
        (["range-sweep", "--d-min-km", "10", "--d-max-km", "5"], None),
        (["range-sweep", "--d-min-km", "0", "--d-max-km", "5"], None),
        (["range-sweep", "--steps", "1"], None),
        (["range-sweep", "--step-km", "0"], None),
        (["range-sweep", "--steps", "5", "--step-km", "1"], None),
        (["coexistence", "--separation-m", "0"], None),
        (["coexistence", "--tx-freq-mhz", "0"], None),
        (["coexistence", "--tx2-freq-mhz", "-10"], None),
        (["coexistence", "--spurious-rejection-db", "-5"], None),
        (["coexistence", "--filter-rejection-db", "-1"], None),
        (["coexistence", "--harmonic-guard-mhz", "0"], None),
        (["coexistence", "--max-ant-dim-m", "0"], None),
        (["analyze", "--freq-mhz", "1e308", "--distance-km", "5", "--json"], None),
        (["coexistence", "--tx-freq-mhz", "1e308", "--separation-m", "0.05", "--json"], None),
        # Wave 1 regressions (P0-08, P1-21: overflow, log10 underflow, non-UTF8, text-mode nan/inf)
        (["analyze", "--tx-power-dbm", "4000"], None),
        (["analyze", "--bandwidth-hz", "1e-200", "--noise-temp-k", "1e-200"], None),
        (["coexistence", "--separation-m", "1e-323"], None),
        (["fresnel", "--freq-mhz", "2450", "--distance-km", "1e306"], None),
        (["analyze", "--atm-loss-db-per-km", "1e308", "--distance-km", "10"], None),
        (["coexistence", "--max-ant-dim-m", "1e200"], None),
        (["analyze", "--config", "/bin/ls"], None),
    ]
    p_non_utf8 = subprocess.run(
        [*py, rf_script, "analyze", "--config", "-"],
        input=b"\xff\xfe",
        capture_output=True,
        check=False,
    )
    assert p_non_utf8.returncode == 2 and b"Error:" in p_non_utf8.stderr and b"Traceback" not in p_non_utf8.stderr, (
        p_non_utf8.returncode, p_non_utf8.stderr
    )
    for bad_args, stdin_data in bad_cases:
        bp = run_cmd([*py, rf_script, *bad_args], stdin_text=stdin_data)
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (
            bad_args, bp.returncode, bp.stderr
        )

    # Wave 2 (v2.2): G-01 (timeout-protected), D-09d/e, D-11, G-07a/b
    g01_p = run_cmd(
        [*py, rf_script, "analyze", "--preset", "elrs_915_50hz",
         "--misc-env-loss-db", "1.0000000000000009e+18",
         "--atm-loss-db-per-km", "0.1", "--json"],
        timeout=2.0,
    )
    assert g01_p.returncode == 0, g01_p.stderr
    g01_res = parse_strict(g01_p.stdout, "G01_rf")
    assert g01_res["link_budget"]["max_range_zero_margin_km"] == 0.0, g01_res["link_budget"]

    imd_res = parse_strict(
        run_cmd([*py, rf_script, "coexistence", "--tx-freq-mhz", "433", "--tx2-freq-mhz", "700", "--json"]).stdout,
        "D09d_imd3_sum",
    )
    assert imd_res["verdict"] == "REDESIGN" and any("2*f1 + f2" in c["expression"] for c in imd_res["spectral_collisions"]), imd_res

    nf_res = parse_strict(
        run_cmd([*py, rf_script, "coexistence", "--tx-freq-mhz", "915", "--tx-power-dbm", "30", "--separation-m", "0.02", "--json"]).stdout,
        "D09e_fspl_clamp",
    )
    assert nf_res["coupling"]["isolation_fspl_tx_freq_db"] >= 0.0, nf_res["coupling"]
    assert nf_res["coupling"]["p_oob_coupled_dbm"] <= 30.0, nf_res["coupling"]

    gr_res = parse_strict(
        run_cmd([*py, rf_script, "fresnel", "--freq-mhz", "5800", "--distance-km", "70", "--d1-km", "35", "--tx-height-m", "20", "--rx-height-m", "200", "--json"]).stdout,
        "D11_grazing",
    )
    assert gr_res["ground_grazing_check"]["grazing_warning"] is True, gr_res["ground_grazing_check"]
    assert gr_res["ground_grazing_check"]["clearance_fraction"] < 0.45, gr_res["ground_grazing_check"]

    pol_res = parse_strict(
        run_cmd([*py, rf_script, "analyze", "--preset", "elrs_915_50hz", "--polarization-angle-deg", "45", "--json"]).stdout,
        "G07a_pol",
    )
    assert abs(pol_res["link_budget"]["polarization_loss_db"] - 3.0103) < 0.01, pol_res["link_budget"]

    obs_p = run_cmd([*py, rf_script, "range-sweep", "--preset", "dji_o3_5800", "--d-min-km", "1", "--d-max-km", "10", "--obstacle-distance-km", "5", "--obstacle-height-m", "20", "--json"])
    assert obs_p.returncode == 0, obs_p.stderr
    parse_strict(obs_p.stdout, "G07b_obs_sweep")

    # Wave 4 regressions: GNSS L5 worst-case isolation, 2*lambda / tx2 near-field, FW G-04d/e & CLI overrides, 10 MB JSON cap
    co_l5 = parse_strict(
        run_cmd([*py, rf_script, "coexistence", "--tx-freq-mhz", "2450", "--tx2-freq-mhz", "433", "--separation-m", "0.5", "--max-ant-dim-m", "0.1", "--json"]).stdout,
        "W4_rf_l5_tx2_nf",
    )
    assert abs(co_l5["coupling"]["gnss_ref_freq_mhz"] - 1176.45) < 1e-6, co_l5["coupling"]
    lam_433 = 299_792_458.0 / 433.0e6
    exp_nf_tx2 = max((2.0 * 0.1 * 0.1) / lam_433, 2.0 * lam_433)
    assert abs(co_l5["near_field"]["d_far_field_2lambda_m"] - 2.0 * lam_433) < 1e-6, co_l5["near_field"]
    assert abs(co_l5["near_field"]["near_field_boundary_m"] - exp_nf_tx2) < 1e-6, co_l5["near_field"]
    assert co_l5["near_field"]["near_field_warning"] is True, co_l5["near_field"]

    fw_script = str(ROOT / "skills/fixed-wing-vtol/scripts/fixed_wing_vtol.py")
    fw_ex = json.loads(run_cmd([*py, fw_script, "example", "--preset", "quadplane_mapping"]).stdout)
    fw_null_m = json.loads(json.dumps(fw_ex))
    fw_null_m["mission"] = None
    p_fwn = run_cmd([*py, fw_script, "compare", "--config", "-", "--json"], stdin_text=json.dumps(fw_null_m))
    assert p_fwn.returncode == 2 and "Traceback" not in p_fwn.stderr and "AttributeError" not in p_fwn.stderr, p_fwn.stderr

    for bad_arch in ("tilt_rotor", "tailsitter"):
        fw_ba = json.loads(json.dumps(fw_ex))
        fw_ba["architecture"] = bad_arch
        p_ba = run_cmd([*py, fw_script, "compare", "--config", "-", "--json"], stdin_text=json.dumps(fw_ba))
        assert p_ba.returncode == 2 and "reserved" in p_ba.stderr.lower(), (bad_arch, p_ba.returncode, p_ba.stderr)

    fw_ct = json.loads(json.dumps(fw_ex))
    fw_ct["mission"]["cruise_time_min"] = 30.0
    fw_ct["mission"]["target_range_km"] = None
    p_rng = run_cmd([*py, fw_script, "analyze", "--config", "-", "--target-range-km", "25", "--json"], stdin_text=json.dumps(fw_ct))
    assert p_rng.returncode == 0, p_rng.stderr
    d_rng = parse_strict(p_rng.stdout, "W4_fw_target_range")
    assert abs(d_rng["energy_budget"]["planned_range_km"] - 25.0) < 1e-3, d_rng["energy_budget"]

    fw_ov = json.loads(json.dumps(fw_ex))
    fw_ov["quadplane"]["delta_cd0_lift_rotors_override"] = 0.005
    p_wm = run_cmd([*py, fw_script, "analyze", "--config", "-", "--lift-rotor-state", "windmilling", "--json"], stdin_text=json.dumps(fw_ov))
    assert p_wm.returncode == 0, p_wm.stderr
    d_wm = parse_strict(p_wm.stdout, "W4_fw_windmilling_ov")
    assert d_wm["quadplane"]["delta_cd0_lift_rotors"] > 0.015, d_wm["quadplane"]

    # 1.2: 10 MB JSON cap on fixed_wing_vtol and rf_link_calc
    big_json_bytes = b" " * (10 * 1024 * 1024 + 64) + b"{}"
    with tempfile.TemporaryDirectory() as big_td:
        big_p = Path(big_td) / "big.json"
        big_p.write_bytes(big_json_bytes)
        for label, cmd in (
            ("fw_big", [*py, fw_script, "analyze", "--config", str(big_p)]),
            ("rf_big", [*py, rf_script, "analyze", "--config", str(big_p)]),
        ):
            bp = run_cmd(cmd)
            assert bp.returncode == 2 and "maximum allowed size" in bp.stderr.lower(), (label, bp.returncode, bp.stderr)


