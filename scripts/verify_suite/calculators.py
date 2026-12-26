"""Numerical smoke tests for core drone engineering calculators."""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import tempfile
from pathlib import Path

from .common import ROOT, parse_strict_json, run_cmd


def run_calculator_smoke_tests() -> None:
    py = [sys.executable, "-B"]

    # 1. powertrain_calc.py
    pt_script = str(ROOT / "skills/powertrain-budget/scripts/powertrain_calc.py")
    ex = run_cmd([*py, pt_script, "--example"])
    assert ex.returncode == 0, ex.stderr
    pt = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=ex.stdout)
    assert pt.returncode == 0, pt.stderr
    pt_res = json.loads(pt.stdout)
    assert pt_res["verdict"] in ("PASS", "CAUTION"), pt_res
    assert pt_res["propulsion"]["twr"] > 2.0
    assert pt_res["propulsion"]["disk_loading_g_dm2"] > 0.0
    assert pt_res["electrical"]["wire_v_drop_pct"] >= 0.0
    assert pt_res["endurance"]["hover_time_min"] > 10.0

    pt_cfg = json.loads(ex.stdout)
    pt_cfg["rotors"] = 6
    pt_cfg["environment"] = {"altitude_m": 2000.0, "temp_c": 30.0}
    pt_cfg["battery"]["pack_ir_ohm"] = 0.03
    pt_cfg["wiring"] = {"main_lead_length_m": 0.35}
    pt_hi = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_cfg))
    assert pt_hi.returncode == 0, pt_hi.stderr
    pt_hi_res = json.loads(pt_hi.stdout)
    assert pt_hi_res["environment"]["rho_kg_m3"] < 1.1
    assert pt_hi_res["propulsion"]["motor_out_twr"] > 1.0
    assert pt_hi_res["electrical"]["v_peak_sag_v"] < pt_hi_res["electrical"]["v_hover_sag_v"]
    assert pt_hi_res["electrical"]["hover_power_w"] > pt_res["electrical"]["hover_power_w"]

    # Coaxial disk loading uses half the rotor count (4 swept disks for X8)
    pt_8_std = json.loads(ex.stdout)
    pt_8_std["rotors"] = 8
    pt_8_std["coaxial"] = False
    pt_8_coax = json.loads(ex.stdout)
    pt_8_coax["rotors"] = 8
    pt_8_coax["coaxial"] = True
    dl_std = json.loads(run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_8_std)).stdout)["propulsion"]["disk_loading_g_dm2"]
    dl_coax = json.loads(run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_8_coax)).stdout)["propulsion"]["disk_loading_g_dm2"]
    assert abs(dl_coax / dl_std - 2.0) < 0.05, (dl_std, dl_coax)

    # Human-readable text report exposes environment, disk loading, sag, and wire drop
    pt_txt = run_cmd([*py, pt_script, "--config", "-"], stdin_text=json.dumps(pt_cfg))
    assert pt_txt.returncode == 0
    for marker in ("Alt =", "Disk Load =", "Motor-Out TWR =", "Sag =", "Wire Drop ="):
        assert marker in pt_txt.stdout, f"Missing '{marker}' in powertrain text report:\n{pt_txt.stdout}"

    # Estimated hover power altitude scaling matches 1/sqrt(rho/rho0)
    est0 = json.loads(ex.stdout)
    del est0["motor"]["hover_power_w"]
    est0["environment"] = {"altitude_m": 0.0, "temp_c": 15.0}
    est_hi = json.loads(json.dumps(est0))
    est_hi["environment"] = {"altitude_m": 2500.0, "temp_c": 15.0}
    r0 = json.loads(run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(est0)).stdout)
    rhi = json.loads(run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(est_hi)).stdout)
    expected_ratio = 1.0 / ((rhi["environment"]["rho_kg_m3"] / r0["environment"]["rho_kg_m3"]) ** 0.5)
    actual_ratio = rhi["electrical"]["hover_power_w"] / r0["electrical"]["hover_power_w"]
    assert abs(actual_ratio - expected_ratio) / expected_ratio < 0.02, (actual_ratio, expected_ratio)

    # Huge pack_ir must trigger REDESIGN and never produce negative sagged voltage
    pt_ir = json.loads(ex.stdout)
    pt_ir["battery"]["pack_ir_ohm"] = 1.0
    ir_res = json.loads(run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_ir)).stdout)
    assert ir_res["verdict"] == "REDESIGN" and ir_res["electrical"]["v_peak_sag_v"] >= 0.0, ir_res

    # Invalid powertrain inputs must exit 2 cleanly with no traceback
    for bad_mod in (
        lambda c: c["battery"].update({"cells_s": 0}),
        lambda c: c["motor"].update({"max_current_a": 0}),
        lambda c: c.update({"dry_mass_no_battery_g": -100}),
        lambda c: c.update({"mission_factor": -0.5}),
    ):
        bc = json.loads(ex.stdout)
        bad_mod(bc)
        bp = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(bc))
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bp.returncode, bp.stderr)

    pt_mrpm = json.loads(ex.stdout)
    pt_mrpm["propeller"]["max_rpm"] = -100
    bp_mrpm = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_mrpm))
    assert bp_mrpm.returncode == 2 and "Error:" in bp_mrpm.stderr and "Traceback" not in bp_mrpm.stderr
    bp_miss = run_cmd([*py, pt_script, "--config", "/nonexistent/pt.json"])
    assert bp_miss.returncode == 2 and "Error:" in bp_miss.stderr and "Traceback" not in bp_miss.stderr
    for bad_mod in (
        lambda c: c["esc"].update({"continuous_a": 50, "burst_a": 40}),
        lambda c: c["battery"].update({"c_rating_cont": 50, "c_rating_burst": 30}),
    ):
        bc = json.loads(ex.stdout)
        bad_mod(bc)
        bp = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(bc))
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr
    bc_nan = json.loads(ex.stdout)
    bc_nan["dry_mass_no_battery_g"] = float("nan")
    bp_nan = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(bc_nan, allow_nan=True))
    assert bp_nan.returncode == 2 and "Error:" in bp_nan.stderr and "Traceback" not in bp_nan.stderr
    bp_list = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text="[1,2,3]")
    assert bp_list.returncode == 2 and "Error:" in bp_list.stderr and "Traceback" not in bp_list.stderr

    # 2. arm_cg_calc.py
    arm_script = str(ROOT / "skills/structural-airframe-analysis/scripts/arm_cg_calc.py")
    cg_ex = run_cmd([*py, arm_script, "cg", "--example"])
    assert cg_ex.returncode == 0, cg_ex.stderr
    cg = run_cmd([*py, arm_script, "cg", "--config", "-", "--wheelbase-mm", "300", "--json"], stdin_text=cg_ex.stdout)
    assert cg.returncode == 0, cg.stderr
    cg_res = json.loads(cg.stdout)
    assert cg_res["total_mass_g"] == 1285.0
    assert cg_res["inertia_kg_m2"]["Izz"] > 0.005, cg_res["inertia_kg_m2"]

    arm = run_cmd([
        *py, arm_script, "arm",
        "--length-mm", "160",
        "--thrust-max-g", "1650",
        "--section", "tube",
        "--od-mm", "16",
        "--id-mm", "14",
        "--hover-rpm", "6000",
        "--max-rpm", "18000",
        "--motor-torque-nm", "0.42",
        "--json",
    ])
    assert arm.returncode == 0, arm.stderr
    arm_res = json.loads(arm.stdout)
    assert arm_res["safety_factor"] > 2.0
    assert arm_res["static_1x_deflection_mm"] < arm_res["tip_deflection_mm"]
    assert arm_res["horizontal_bending_stress_mpa"] > 0.0
    assert arm_res["peak_stress_mpa"] > arm_res["vertical_bending_stress_mpa"]
    assert "torsional_shear_mpa" not in arm_res
    assert arm_res["natural_freq_hz"] > 50.0
    assert any("operating band" in w for w in arm_res["warnings"]), arm_res["warnings"]

    # D-13: separate --arm-torsion-nm w/ load_factor, --shear-strength-mpa, CFRP warning & FRD example
    arm_tor = run_cmd([
        *py, arm_script, "arm",
        "--length-mm", "160",
        "--thrust-max-g", "1650",
        "--load-factor", "3.0",
        "--section", "tube",
        "--od-mm", "16",
        "--id-mm", "14",
        "--arm-torsion-nm", "0.42",
        "--shear-strength-mpa", "60.0",
        "--json",
    ])
    assert arm_tor.returncode == 0, arm_tor.stderr
    arm_tor_res = json.loads(arm_tor.stdout)
    assert abs(arm_tor_res["design_torsion_nm"] - 1.26) < 1e-6, arm_tor_res
    assert arm_tor_res["torsional_shear_mpa"] > 0.0 and arm_tor_res["safety_factor_shear"] > 0.0
    assert arm_tor_res["safety_factor_vm"] > 0.0
    assert any("cfrp" in w.lower() and "von mises" in w.lower() for w in arm_tor_res["warnings"]), arm_tor_res["warnings"]
    cg_ex_items = json.loads(cg_ex.stdout)
    assert cg_res["coordinate_frame"] == "FRD", cg_res
    assert [c["z_mm"] for c in cg_ex_items if "Battery" in c["name"]][0] < 0.0
    assert [c["z_mm"] for c in cg_ex_items if "Camera" in c["name"]][0] > 0.0

    # Thin-wall tube buckling warning (D/t > 30)
    arm_thin = run_cmd([
        *py, arm_script, "arm",
        "--length-mm", "160",
        "--thrust-max-g", "1650",
        "--section", "tube",
        "--od-mm", "20",
        "--id-mm", "19.4",
        "--json",
    ])
    assert arm_thin.returncode == 0, arm_thin.stderr
    thin_res = json.loads(arm_thin.stdout)
    assert thin_res["d_over_t"] > 30.0
    assert any("D/t" in w for w in thin_res["warnings"]), thin_res["warnings"]
    thin_txt = run_cmd([*py, arm_script, "arm", "--length-mm", "160", "--thrust-max-g", "1650", "--section", "tube", "--od-mm", "20", "--id-mm", "19.4"])
    assert thin_txt.returncode == 0 and "Tube Wall" in thin_txt.stdout and "D/t=" in thin_txt.stdout
    arm_miss = run_cmd([*py, arm_script, "cg", "--config", "/nonexistent/cg.json"])
    assert arm_miss.returncode == 2 and "Error:" in arm_miss.stderr and "Traceback" not in arm_miss.stderr

    # Invalid arm & CG inputs must exit 2 cleanly with no traceback
    for bad_args, bad_in in [
        (["arm", "--length-mm", "-10", "--thrust-max-g", "1000", "--section", "tube", "--od-mm", "16"], None),
        (["arm", "--length-mm", "nan", "--thrust-max-g", "1000", "--section", "tube", "--od-mm", "16"], None),
        (["arm", "--length-mm", "1e200", "--thrust-max-g", "1000", "--section", "tube", "--od-mm", "16"], None),
        (["arm", "--length-mm", "160", "--thrust-max-g", "1650", "--section", "tube", "--od-mm", "16", "--hover-rpm", "18000", "--max-rpm", "6000"], None),
        (["arm", "--length-mm", "160", "--thrust-max-g", "1650", "--section", "tube", "--od-mm", "16", "--blades", "0"], None),
        (["arm", "--length-mm", "160", "--thrust-max-g", "1650", "--section", "tube", "--od-mm", "16", "--tip-mass-g", "-50"], None),
        (["cg", "--config", "-"], json.dumps([{"name": "bad", "mass_g": -50, "x_mm": 0, "y_mm": 0, "z_mm": 0}])),
        (["cg", "--config", "-"], json.dumps([{"name": "bad", "mass_g": 100, "x_mm": 0, "y_mm": 0, "z_mm": 0, "dims_mm": [10, 20]}])),
        (["cg", "--config", "-"], "{}"),
        (["cg", "--config", "-"], '["bad"]'),
    ]:
        bp = run_cmd([*py, arm_script, *bad_args], stdin_text=bad_in)
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_args, bp.returncode, bp.stderr)

    # 3. pcb_trace_calc.py
    pcb_script = str(ROOT / "skills/pcb-hardware-review/scripts/pcb_trace_calc.py")
    tr = run_cmd([*py, pcb_script, "trace", "--current-a", "30", "--copper-oz", "2", "--v-max", "25.2", "--json"])
    assert tr.returncode == 0, tr.stderr
    tr_res = json.loads(tr.stdout)
    assert tr_res["min_width_mm"] > 1.0 and tr_res["voltage_drop_mv"] > 0.0
    assert tr_res["ipc2152_plane_width_mm"] < tr_res["min_width_mm"]
    assert tr_res["min_stitching_vias"] >= 20
    assert tr_res["clearance_uncoated_mm"] > 0.0

    tr_int = run_cmd([*py, pcb_script, "trace", "--current-a", "20", "--layer", "internal", "--v-max", "50.4", "--json"])
    assert tr_int.returncode == 0, tr_int.stderr
    assert json.loads(tr_int.stdout)["clearance_internal_mm"] == 0.1
    tr_txt = run_cmd([*py, pcb_script, "trace", "--current-a", "20", "--layer", "internal", "--v-max", "50.4"])
    assert tr_txt.returncode == 0 and "=== PCB Trace Check" in tr_txt.stdout and "Clearance (B1)" in tr_txt.stdout

    # Wave 2: D-06 (IPC-2152 internal <= external), D-09f (>500V), D-09g (1.8V UM10204), G-06b (invalid layer)
    spec_ptc = importlib.util.spec_from_file_location("_w2_ptc", pcb_script)
    assert spec_ptc is not None and spec_ptc.loader is not None
    ptc_mod = importlib.util.module_from_spec(spec_ptc)
    spec_ptc.loader.exec_module(ptc_mod)
    t_ext_30 = ptc_mod.calc_trace(30.0, 10.0, 1.0, "external", 50.0)
    t_int_30 = ptc_mod.calc_trace(30.0, 10.0, 1.0, "internal", 50.0)
    assert t_int_30["ipc2152_plane_width_mm"] <= t_ext_30["ipc2152_plane_width_mm"], (t_ext_30, t_int_30)
    t_1kv = ptc_mod.calc_trace(10.0, 10.0, 1.0, "external", 50.0, v_max=1000.0)
    assert abs(t_1kv["clearance_uncoated_mm"] - 5.0) < 1e-6 and abs(t_1kv["clearance_coated_mm"] - 2.325) < 1e-6, t_1kv
    t_1kv_int = ptc_mod.calc_trace(10.0, 10.0, 1.0, "internal", 50.0, v_max=1000.0)
    assert abs(t_1kv_int["clearance_internal_mm"] - 1.5) < 1e-6, t_1kv_int
    i2c_18 = ptc_mod.calc_i2c(1.8, 100.0, "fast")
    assert i2c_18["rp_min_ohm"] == 720.0, i2c_18
    bad_layer_raised = False
    try:
        ptc_mod.calc_trace(10.0, 10.0, 1.0, "outer", 50.0, v_max=60.0)
    except ValueError:
        bad_layer_raised = True
    assert bad_layer_raised, "calc_trace must reject invalid layer='outer'"

    i2c = run_cmd([
        *py, pcb_script, "i2c",
        "--vdd", "3.3",
        "--bus-cap-pf", "100",
        "--mode", "fast",
        "--existing-pullups-ohm", "4700,4700",
        "--json",
    ])
    assert i2c.returncode == 0, i2c.stderr
    i2c_res = json.loads(i2c.stdout)
    assert i2c_res["rp_min_ohm"] < i2c_res["rp_max_ohm"]
    assert i2c_res["recommended_e24_ohm"] is not None
    assert abs(i2c_res["existing_parallel_ohm"] - 2350.0) < 1.0
    assert i2c_res["existing_in_window"] is True

    div = run_cmd([*py, pcb_script, "divider", "--cells-s", "6", "--r-top-ohm", "100000", "--r-bot-ohm", "10000", "--json"])
    assert div.returncode == 0, div.stderr
    div_res = json.loads(div.stdout)
    assert div_res["v_adc_max_v"] < 3.3
    assert div_res["scale_v_per_v"] == 11.0
    assert div_res["ardupilot_batt_volt_mult"] == 11.0
    assert div_res["px4_bat1_v_div"] == 11.0
    assert div_res["r_top_power_mw"] > 0.0
    assert div_res["r_bot_power_mw"] > 0.0
    div_hot = json.loads(run_cmd([*py, pcb_script, "divider", "--v-max", "50", "--r-top-ohm", "100", "--r-bot-ohm", "100", "--json"]).stdout)
    assert div_hot["r_bot_power_mw"] > 62.5 and any("R_bot dissipation" in w for w in div_hot["warnings"]), div_hot

    sh = run_cmd([*py, pcb_script, "shunt", "--current-max-a", "80", "--shunt-mohm", "1.0", "--amp-gain", "20", "--json"])
    assert sh.returncode == 0, sh.stderr
    sh_res = json.loads(sh.stdout)
    assert sh_res["v_adc_max_v"] == 1.6 and sh_res["ardupilot_batt_amp_pervlt"] == 50.0 and sh_res["px4_bat1_a_per_v"] == 50.0
    sh_hot = json.loads(run_cmd([*py, pcb_script, "shunt", "--current-max-a", "120", "--shunt-mohm", "2.0", "--amp-gain", "10", "--json"]).stdout)
    assert any("3 W" in w for w in sh_hot["warnings"]), sh_hot
    tr_hot = json.loads(run_cmd([*py, pcb_script, "trace", "--current-a", "30", "--temp-rise-c", "120", "--json"]).stdout)
    assert any("FR-4 Tg" in w for w in tr_hot["warnings"]), tr_hot

    # I2C no-window text formatting & clean divider validation errors
    i2c_none = run_cmd([*py, pcb_script, "i2c", "--vdd", "3.3", "--bus-cap-pf", "1000", "--mode", "fast"])
    assert i2c_none.returncode == 0 and "no valid E24" in i2c_none.stdout and "None ohm" not in i2c_none.stdout
    for bad_pcb in [
        ["divider", "--r-top-ohm", "10000", "--r-bot-ohm", "1000", "--v-max", "-5"],
        ["divider", "--r-top-ohm", "10000", "--r-bot-ohm", "1000", "--cells-s", "6", "--v-max", "12.6"],
        ["i2c", "--existing-pullups-ohm", " , "],
        ["i2c", "--existing-pullups-ohm", "nan,4700"],
        ["i2c", "--existing-pullups-ohm", "inf,4700"],
        ["i2c", "--iol-ma", "0"],
        ["i2c", "--vol-max", "-1"],
        ["trace", "--current-a", "inf"],
    ]:
        bp = run_cmd([*py, pcb_script, *bad_pcb])
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_pcb, bp.returncode, bp.stderr)

    # 4. frame_transform.py
    ft_script = str(ROOT / "skills/flight-software-sitl/scripts/frame_transform.py")
    vec = run_cmd([*py, ft_script, "vec", "--from", "ned", "--to", "enu", "--x", "10", "--y", "2", "--z", "-5", "--json"])
    assert vec.returncode == 0, vec.stderr
    assert json.loads(vec.stdout)["output"] == [2.0, 10.0, 5.0]

    q_in = [0.92388, 0.0, 0.0, 0.382683]
    q1 = run_cmd([*py, ft_script, "quat", "--from", "ned_frd", "--to", "enu_flu", "--q", *(str(v) for v in q_in), "--json"])
    assert q1.returncode == 0, q1.stderr
    q_mid = json.loads(q1.stdout)["quaternion"]
    q2 = run_cmd([*py, ft_script, "quat", "--from", "enu_flu", "--to", "ned_frd", "--q", *(str(v) for v in q_mid), "--json"])
    assert q2.returncode == 0, q2.stderr
    q_back = json.loads(q2.stdout)["quaternion"]
    for a, b in zip(q_in, q_back):
        assert abs(a - b) < 1e-4, f"Quaternion round-trip mismatch: {q_in} -> {q_back}"

    e1 = run_cmd([*py, ft_script, "euler", "--frame", "ned_frd", "--roll-deg", "12.5", "--pitch-deg", "-8.0", "--yaw-deg", "45.0", "--json"])
    assert e1.returncode == 0, e1.stderr
    qe = json.loads(e1.stdout)["quaternion"]
    e2 = run_cmd([*py, ft_script, "euler", "--frame", "ned_frd", "--q", *(str(v) for v in qe), "--json"])
    assert e2.returncode == 0, e2.stderr
    rpy_back = json.loads(e2.stdout)["euler_deg_zyx"]
    assert abs(rpy_back["roll"] - 12.5) < 0.05 and abs(rpy_back["pitch"] + 8.0) < 0.05 and abs(rpy_back["yaw"] - 45.0) < 0.05

    br = run_cmd([*py, ft_script, "board-rot", "--id", "4", "--json"])
    assert br.returncode == 0, br.stderr
    assert json.loads(br.stdout)["name"] == "ROTATION_YAW_180"
    assert json.loads(run_cmd([*py, ft_script, "board-rot", "--name", "YAW_45", "--json"]).stdout)["id"] == 1
    assert json.loads(run_cmd([*py, ft_script, "board-rot", "--name", "ROLL_180_YAW_180", "--json"]).stdout)["id"] == 12
    assert json.loads(run_cmd([*py, ft_script, "board-rot", "--id", "16", "--json"]).stdout)["name"] == "ROTATION_ROLL_90"
    for bad_ft in [
        ["euler", "--roll-deg", "10", "--pitch-deg", "0", "--yaw-deg", "0", "--q", "1", "0", "0", "0"],
        ["board-rot", "--id", "0", "--name", "YAW_90"],
        ["notch", "--rpm", "12000", "--hover-rpm", "-100"],
        ["notch", "--rpm", "10000", "--hover-rpm", "15000"],
        ["lla", "--lat0", "95", "--lon0", "0", "--alt0", "0", "--frame", "ned", "--to-local", "--lat", "95", "--lon", "0", "--alt", "0"],
        ["quat", "--from", "ned_frd", "--to", "enu_flu", "--q", "0", "0", "0", "0"],
        ["quat", "--from", "ned_frd", "--to", "enu_flu", "--q", "nan", "0", "0", "0"],
        ["quat", "--from", "ned_frd", "--to", "enu_flu", "--q", "inf", "0", "0", "0"],
        ["vec", "--from", "ned", "--to", "enu", "--x", "nan", "--y", "0", "--z", "0"],
    ]:
        bp = run_cmd([*py, ft_script, *bad_ft])
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_ft, bp.returncode, bp.stderr)

    # Wave 2 regression (P1-06): overflow/underflow-safe quaternion normalization
    # Also test -inf directly (CLI argparse treats '-inf' as a flag token before reaching handler)
    spec_ft = importlib.util.spec_from_file_location("_w2_ft", ft_script)
    assert spec_ft is not None and spec_ft.loader is not None
    mod_ft = importlib.util.module_from_spec(spec_ft)
    spec_ft.loader.exec_module(mod_ft)
    for bad_q in (
        (0.0, 0.0, 0.0, 0.0),
        (math.inf, 0.0, 0.0, 0.0),
        (-math.inf, 0.0, 0.0, 0.0),
        (math.nan, 0.0, 0.0, 0.0),
    ):
        raised_q = False
        try:
            mod_ft.quat_wxyz_to_rot(*bad_q)
        except ValueError:
            raised_q = True
        assert raised_q, f"quat_wxyz_to_rot failed to reject {bad_q}"
    bp_neg_inf = run_cmd([*py, ft_script, "quat", "--from", "ned_frd", "--to", "enu_flu", "--q", "-inf", "0", "0", "0"])
    assert bp_neg_inf.returncode == 2 and "Traceback" not in bp_neg_inf.stderr, bp_neg_inf.stderr
    q_ref_res = json.loads(q1.stdout)
    for scale_str in ("1e200", "1e-200"):
        q_scaled = [f"{v}{scale_str.lstrip('1')}" for v in q_in]
        qs_proc = run_cmd([*py, ft_script, "quat", "--from", "ned_frd", "--to", "enu_flu", "--q", *q_scaled, "--json"])
        assert qs_proc.returncode == 0, (scale_str, qs_proc.stderr)
        qs_res = json.loads(qs_proc.stdout)
        for a, b in zip(q_ref_res["quaternion"], qs_res["quaternion"]):
            assert abs(a - b) < 1e-6, (scale_str, q_ref_res, qs_res)
        es_proc = run_cmd([*py, ft_script, "euler", "--frame", "ned_frd", "--q", *q_scaled, "--json"])
        assert es_proc.returncode == 0, (scale_str, es_proc.stderr)
        es_rpy = json.loads(es_proc.stdout)["euler_deg_zyx"]
        assert abs(es_rpy["yaw"] - 45.0) < 0.05, (scale_str, es_rpy)
    q_max_proc = run_cmd([*py, ft_script, "euler", "--frame", "ned_frd", "--q", "1e308", "0", "0", "1e308", "--json"])
    assert q_max_proc.returncode == 0, q_max_proc.stderr
    assert abs(json.loads(q_max_proc.stdout)["euler_deg_zyx"]["yaw"] - 90.0) < 0.05, q_max_proc.stdout
    # Antimeridian wrap & D-12 exact WGS84 ECEF (< 1 mm round-trip at 10 km, 50 km, antimeridian)
    def _ref_lla_to_ecef(la: float, lo: float, h: float) -> tuple[float, float, float]:
        a_w, f_w = 6378137.0, 1.0 / 298.257223563
        e2_w = f_w * (2.0 - f_w)
        lr, or_ = math.radians(la), math.radians(lo)
        sl, cl = math.sin(lr), math.cos(lr)
        nw = a_w / math.sqrt(1.0 - e2_w * sl * sl)
        return ((nw + h) * cl * math.cos(or_), (nw + h) * cl * math.sin(or_), (nw * (1.0 - e2_w) + h) * sl)

    for label_lla, la0, lo0, h0, la1, lo1, h1 in (
        ("10km", 45.0, 0.0, 1000.0, 45.09, 0.127, 1000.0),
        ("50km", 60.0, 0.0, 0.0, 60.45, 0.90, 0.0),
        ("antimeridian", 0.0, 179.999, 100.0, 0.0, -179.999, 125.0),
    ):
        loc_res = json.loads(run_cmd([
            *py, ft_script, "lla",
            "--lat0", str(la0), "--lon0", str(lo0), "--alt0", str(h0),
            "--frame", "ned", "--to-local",
            "--lat", str(la1), "--lon", str(lo1), "--alt", str(h1), "--json",
        ]).stdout)
        assert loc_res["altitude_datum"] == "alt_ellipsoidal_m", loc_res
        x0, y0, z0 = _ref_lla_to_ecef(la0, lo0, h0)
        x1, y1, z1 = _ref_lla_to_ecef(la1, lo1, h1)
        dx, dy, dz = x1 - x0, y1 - y0, z1 - z0
        sl0, cl0 = math.sin(math.radians(la0)), math.cos(math.radians(la0))
        so0, co0 = math.sin(math.radians(lo0)), math.cos(math.radians(lo0))
        ref_ned = [
            -sl0 * co0 * dx - sl0 * so0 * dy + cl0 * dz,
            -so0 * dx + co0 * dy,
            -cl0 * co0 * dx - cl0 * so0 * dy - sl0 * dz,
        ]
        for a, b in zip(loc_res["local_m"], ref_ned):
            assert abs(a - b) < 1e-3, (label_lla, loc_res["local_m"], ref_ned)
        rt_lla = json.loads(run_cmd([
            *py, ft_script, "lla",
            "--lat0", str(la0), "--lon0", str(lo0), "--alt0", str(h0),
            "--frame", "ned", "--to-lla",
            "--x", str(loc_res["local_m"][0]), "--y", str(loc_res["local_m"][1]), "--z", str(loc_res["local_m"][2]), "--json",
        ]).stdout)
        rt_loc = mod_ft.convert_lla(la0, lo0, h0, "ned", rt_lla["lla"][0], rt_lla["lla"][1], rt_lla["lla"][2], None, None, None, "to_local")["local_m"]
        rt_err_m = math.sqrt(sum((a - b) ** 2 for a, b in zip(loc_res["local_m"], rt_loc)))
        assert rt_err_m < 1e-3, (label_lla, rt_err_m, loc_res["local_m"], rt_loc)
        if label_lla == "antimeridian":
            assert 220.0 < loc_res["local_m"][1] < 226.0, loc_res
            assert abs(rt_lla["lla"][1] - (-179.999)) < 1e-6, rt_lla
    br_txt = run_cmd([*py, ft_script, "board-rot", "--id", "10"])
    assert br_txt.returncode == 0 and "=== Board Rotation [10]" in br_txt.stdout

    lla1 = run_cmd([
        *py, ft_script, "lla",
        "--lat0", "-23.55052", "--lon0", "-46.63331", "--alt0", "760.0",
        "--frame", "ned", "--to-local",
        "--lat", "-23.54962", "--lon", "-46.63233", "--alt", "785.0",
        "--json",
    ])
    assert lla1.returncode == 0, lla1.stderr
    loc = json.loads(lla1.stdout)["local_m"]
    lla2 = run_cmd([
        *py, ft_script, "lla",
        "--lat0", "-23.55052", "--lon0", "-46.63331", "--alt0", "760.0",
        "--frame", "ned", "--to-lla",
        "--x", str(loc[0]), "--y", str(loc[1]), "--z", str(loc[2]),
        "--json",
    ])
    assert lla2.returncode == 0, lla2.stderr
    lla_back = json.loads(lla2.stdout)["lla"]
    assert abs(lla_back[0] - (-23.54962)) < 1e-6 and abs(lla_back[1] - (-46.63233)) < 1e-6 and abs(lla_back[2] - 785.0) < 1e-3

    notch = run_cmd([*py, ft_script, "notch", "--rpm", "12000", "--hover-rpm", "6000", "--blades", "2", "--poles", "14", "--json"])
    assert notch.returncode == 0, notch.stderr
    n_res = json.loads(notch.stdout)
    assert n_res["motor_1x_hz"] == 200.0
    assert n_res["blade_pass_1x_hz"] == 400.0
    assert n_res["electrical_freq_hz"] == 1400.0
    assert n_res["ardupilot_params"]["INS_HNTCH_FREQ"] == 100.0
    assert n_res["ardupilot_params"]["INS_HNTCH_MODE"] == 1
    assert n_res["ardupilot_params"]["INS_HNTCH_HMNCS"] == 3
    assert n_res["px4_params"]["IMU_GYRO_NF0_FRQ"] == 100.0

    # D-22: notch BW clamps & 3-blade harmonics
    n_lo = json.loads(run_cmd([*py, ft_script, "notch", "--rpm", "450", "--blades", "2", "--poles", "14", "--json"]).stdout)
    assert n_lo["ardupilot_params"]["INS_HNTCH_BW"] <= 0.5 * n_lo["ardupilot_params"]["INS_HNTCH_FREQ"] + 1e-9, n_lo
    n_hi = json.loads(run_cmd([*py, ft_script, "notch", "--rpm", "30000", "--blades", "2", "--poles", "14", "--json"]).stdout)
    assert n_hi["px4_params"]["IMU_GYRO_NF0_BW"] <= 100.0, n_hi
    n_b3 = json.loads(run_cmd([*py, ft_script, "notch", "--rpm", "6000", "--blades", "3", "--poles", "14", "--json"]).stdout)
    assert n_b3["ardupilot_params"]["INS_HNTCH_HMNCS"] == 7, n_b3
    assert n_b3["ardupilot_params"]["INS_HNTCH_MODE"] == 1, n_b3

    # 5. uav_physics_sim.py
    sim_script = str(ROOT / "skills/uav-flight-physics-sim/scripts/uav_physics_sim.py")

    # 5a. Symmetric quad hover trim
    qt = run_cmd([*py, sim_script, "trim", "--preset", "quad", "--json"])
    assert qt.returncode == 0, qt.stderr
    qt_res = json.loads(qt.stdout)
    assert qt_res["feasible"] is True and qt_res["verdict"] == "PASS"
    assert abs(qt_res["summary"]["net_yaw_torque_nm"]) < 1e-4

    # 5b. Off-center front payload shifts load to front motors (M1_FR, M3_FL > M2_RL, M4_RR)
    qf = run_cmd([*py, sim_script, "trim", "--preset", "quad", "--payload-g", "400", "--payload-x-mm", "90", "--json"])
    assert qf.returncode == 0, qf.stderr
    qf_res = json.loads(qf.stdout)
    assert qf_res["feasible"] is True
    by_id = {r["id"]: r for r in qf_res["rotors"]}
    assert by_id["M1_FR"]["thrust_g"] > by_id["M2_RL"]["thrust_g"]
    assert by_id["M1_FR"]["torque_nm"] > by_id["M2_RL"]["torque_nm"]

    # 5c. Tight rotor spacing increases wake interference factor kappa_wake
    q_ex = json.loads(run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout)
    for r in q_ex["rotors"]:
        r["x_mm"] *= 0.85
        r["y_mm"] *= 0.85
    qt_tight = run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(q_ex))
    assert qt_tight.returncode == 0, qt_tight.stderr
    qt_tight_res = json.loads(qt_tight.stdout)
    assert qt_tight_res["wake_interference"]["mean_kappa"] > qt_res["wake_interference"]["mean_kappa"]

    # 5d. Coaxial X8 wake interference: lower rotors incur higher kappa_wake than upper rotors
    coax = run_cmd([*py, sim_script, "trim", "--preset", "coax", "--json"])
    assert coax.returncode == 0, coax.stderr
    coax_res = json.loads(coax.stdout)
    assert coax_res["wake_interference"]["coaxial_pairs"] > 0
    coax_by_id = {r["id"]: r for r in coax_res["rotors"]}
    assert coax_by_id["L_FR"]["kappa_wake"] > coax_by_id["U_FR"]["kappa_wake"]

    # 5e. Motor-out redundancy: hex & coax balance yaw torque, quad cleanly reports infeasible
    hx_fail = run_cmd([*py, sim_script, "trim", "--preset", "hex", "--fail-rotor", "M1", "--json"])
    assert hx_fail.returncode == 0, hx_fail.stderr
    assert json.loads(hx_fail.stdout)["feasible"] is True
    coax_fail = run_cmd([*py, sim_script, "trim", "--preset", "coax", "--fail-rotor", "U_FR", "--json"])
    assert coax_fail.returncode == 0, coax_fail.stderr
    coax_fail_res = json.loads(coax_fail.stdout)
    assert coax_fail_res["feasible"] is True
    assert abs(coax_fail_res["summary"]["net_yaw_torque_nm"]) < 1e-3, coax_fail_res["summary"]
    q_fail = run_cmd([*py, sim_script, "trim", "--preset", "quad", "--fail-rotor", "M1_FR", "--json"])
    assert q_fail.returncode == 0, q_fail.stderr
    assert json.loads(q_fail.stdout)["feasible"] is False

    # 5e2. Enforce motor current & battery C-rating limits
    q_lim = json.loads(run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout)
    q_lim["motor"]["max_current_a"] = 5.0
    q_lim["battery"]["c_rating_cont"] = 1.0
    ql_proc = run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(q_lim))
    assert ql_proc.returncode == 0, ql_proc.stderr
    ql_res = json.loads(ql_proc.stdout)
    assert ql_res["verdict"] == "REDESIGN", ql_res
    assert len(ql_res["warnings"]) >= 2

    # 5f. Payload sweep & speed sweep (incl. headwind groundspeed vs airspeed & skewed wake)
    ps = run_cmd([*py, sim_script, "payload-sweep", "--preset", "quad", "--max-payload-g", "1000", "--steps", "5", "--json"])
    assert ps.returncode == 0, ps.stderr
    ps_res = json.loads(ps.stdout)
    assert ps_res["max_safe_payload_g"] > 0.0
    assert ps_res["rows"][-1]["auw_g"] > ps_res["rows"][0]["auw_g"]

    ss = run_cmd([*py, sim_script, "speed-sweep", "--preset", "quad", "--max-speed-ms", "18", "--step-ms", "6", "--json"])
    assert ss.returncode == 0, ss.stderr
    ss_res = json.loads(ss.stdout)
    assert ss_res["max_range_km"] > 0.0
    assert ss_res["rows"][-1]["drag_n"] > ss_res["rows"][0]["drag_n"]
    assert ss_res["rows"][-1]["tilt_deg"] > ss_res["rows"][0]["tilt_deg"]

    ss_hw = run_cmd([*py, sim_script, "speed-sweep", "--preset", "quad", "--max-speed-ms", "16", "--step-ms", "4", "--headwind-ms", "5", "--json"])
    assert ss_hw.returncode == 0, ss_hw.stderr
    hw_rows = json.loads(ss_hw.stdout)["rows"]
    assert hw_rows[0]["groundspeed_ms"] == 0.0 and hw_rows[0]["air_rel_ms"] == 5.0 and hw_rows[0]["range_km"] == 0.0
    assert max(r["max_kappa_wake"] for r in hw_rows) > hw_rows[0]["max_kappa_wake"], hw_rows

    # 5g. 6-DOF gust simulation stability & instantaneous peak torque/current > hover
    sim6 = run_cmd([*py, sim_script, "sim", "--preset", "quad", "--duration-s", "5.0", "--gust-ms", "15.0", "--json"])
    assert sim6.returncode == 0, sim6.stderr
    sim6_res = json.loads(sim6.stdout)
    assert sim6_res["stable"] is True
    assert sim6_res["max_alt_error_m"] < 1.0
    assert sim6_res["peak_motor_torque_nm"] > qt_res["summary"]["peak_motor_torque_nm"], sim6_res
    assert sim6_res["peak_motor_current_a"] > qt_res["summary"]["peak_motor_current_a"], sim6_res

    # 5h. 6-DOF payload-drop stability (standard + heavy off-center drop)
    sim_drop = run_cmd([*py, sim_script, "sim", "--preset", "quad", "--duration-s", "8.0", "--gust-ms", "0.0", "--payload-drop-s", "2.0", "--json"])
    assert sim_drop.returncode == 0, sim_drop.stderr
    drop_res = json.loads(sim_drop.stdout)
    assert drop_res["stable"] is True, drop_res
    assert drop_res["max_tilt_deg"] < 25.0, drop_res
    assert drop_res["max_alt_error_m"] < 0.5, drop_res

    sim_heavy_drop = run_cmd([
        *py, sim_script, "sim",
        "--preset", "quad", "--payload-g", "500", "--payload-x-mm", "80",
        "--duration-s", "8.0", "--gust-ms", "0.0", "--payload-drop-s", "2.0", "--json",
    ])
    assert sim_heavy_drop.returncode == 0, sim_heavy_drop.stderr
    hd_res = json.loads(sim_heavy_drop.stdout)
    assert hd_res["stable"] is True, hd_res
    assert hd_res["max_tilt_deg"] < 35.0, hd_res

    # 5i. Unified groundspeed/airspeed semantics, exact diagonal tilt, critical sag & clean errors
    tr_gw = run_cmd([*py, sim_script, "trim", "--preset", "quad", "--groundspeed-ms", "10", "--wind-ms", "5", "--json"])
    assert tr_gw.returncode == 0, tr_gw.stderr
    gw_aero = json.loads(tr_gw.stdout)["aero"]
    assert gw_aero["groundspeed_ms"] == 10.0 and gw_aero["airspeed_ms"] == 15.0 and gw_aero["air_rel_ms"] == 15.0

    d45 = json.loads(run_cmd([*py, sim_script, "trim", "--preset", "quad", "--wind-ms", "15", "--wind-dir-deg", "45", "--json"]).stdout)
    true_tilt = math.degrees(math.atan2(d45["aero"]["drag_n"], d45["mass"]["auw_kg"] * 9.80665))
    assert abs(d45["aero"]["tilt_deg"] - true_tilt) < 0.15, (d45["aero"]["tilt_deg"], true_tilt)

    q_sag = json.loads(run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout)
    q_sag["battery"]["pack_ir_ohm"] = 0.5
    sag_res = json.loads(run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(q_sag)).stdout)
    assert sag_res["verdict"] == "REDESIGN", sag_res

    for bad_sim_args in [
        ["speed-sweep", "--preset", "quad", "--step-ms", "0"],
        ["payload-sweep", "--preset", "quad", "--steps", "0"],
        ["sim", "--preset", "quad", "--dt", "0"],
        ["sim", "--preset", "quad", "--duration-s", "-1"],
        ["sim", "--preset", "quad", "--duration-s", "0.001", "--dt", "0.005"],
        ["sim", "--preset", "quad", "--gust-duration-s", "-2"],
        ["sim", "--preset", "quad", "--payload-drop-s", "-1"],
        ["trim", "--preset", "quad", "--payload-g", "-50"],
        ["trim", "--preset", "quad", "--wind-ms", "-5"],
        ["trim", "--preset", "quad", "--wind-ms", "nan"],
        ["trim", "--preset", "quad", "--wind-ms", "inf"],
        ["trim", "--config", "/nonexistent/uav.json"],
    ]:
        bp = run_cmd([*py, sim_script, *bad_sim_args])
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_sim_args, bp.returncode, bp.stderr)

    # Fuzz invalid config fields inside uav_physics_sim.py
    q_tpl = json.loads(run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout)
    for mod in (
        lambda c: c["propeller"].update({"diameter_in": 0}),
        lambda c: c["propeller"].update({"max_rpm": 0}),
        lambda c: c["motor"].update({"kv": 0}),
        lambda c: c["esc"].update({"efficiency": 0}),
        lambda c: c["battery"].update({"cells_s": 0}),
        lambda c: c["battery"].update({"dod": 0}),
        lambda c: c["battery"].update({"pack_ir_ohm": -0.1}),
        lambda c: c.update({"rotors": []}),
        lambda c: c["rotors"][1].update({"id": c["rotors"][0]["id"]}),
        lambda c: c["rotors"][0].update({"spin": 0}),
    ):
        bc = json.loads(json.dumps(q_tpl))
        mod(bc)
        bp = run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(bc))
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bp.returncode, bp.stderr)

    # All rotors disabled must cleanly return INFEASIBLE (rc=0, feasible=False)
    bc_off = json.loads(json.dumps(q_tpl))
    for r in bc_off["rotors"]:
        r["enabled"] = False
    off_proc = run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(bc_off))
    assert off_proc.returncode == 0 and json.loads(off_proc.stdout)["feasible"] is False
    for raw_bad in ("[1,2,3]", "null"):
        bp = run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=raw_bad)
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (raw_bad, bp.returncode, bp.stderr)

    # Wave 1 regressions: P0-07, P0-09, P0-10, P0-11, P1-20 across Phase-1 calculators
    pt_tpl = json.loads(run_cmd([*py, pt_script, "--example"]).stdout)
    arm_script = str(ROOT / "skills/structural-airframe-analysis/scripts/arm_cg_calc.py")
    pcb_script = str(ROOT / "skills/pcb-hardware-review/scripts/pcb_trace_calc.py")

    fail_sim_res = run_cmd([*py, sim_script, "sim", "--fail-rotor", "M1_FR"])
    assert fail_sim_res.returncode == 0 and "feasible: False" in fail_sim_res.stdout and "Traceback" not in fail_sim_res.stderr, (
        fail_sim_res.returncode, fail_sim_res.stdout, fail_sim_res.stderr
    )
    w1_sim_cases: list[tuple[list[str], str | None]] = [
        (["trim", "--config", "-"], '{"rotors":[null]}'),
        (["speed-sweep", "--max-speed-ms", "100", "--step-ms", "1e-9"], None),
        (["payload-sweep", "--steps", "100000"], None),
        (["sim", "--duration-s", "10000", "--dt", "0.001"], None),
    ]
    for mut in (
        lambda c: c.__setitem__("esc", []),
        lambda c: c["propeller"].__setitem__("diameter_in", 1e-100),
        lambda c: c["battery"].__setitem__("cells_s", True),
        lambda c: c["airframe"].__setitem__("cd_area_front_m2", -0.5),
    ):
        bc = json.loads(json.dumps(q_tpl))
        mut(bc)
        w1_sim_cases.append((["trim", "--config", "-", "--json"], json.dumps(bc)))
    bc_div = json.loads(json.dumps(q_tpl))
    bc_div["airframe"]["cd_area_front_m2"] = 1e200
    w1_sim_res = run_cmd([*py, sim_script, "sim", "--config", "-", "--gust-ms", "1e100", "--gust-start-s", "0", "--json"], stdin_text=json.dumps(bc_div))
    assert w1_sim_res.returncode == 0 and math.isfinite(json.loads(w1_sim_res.stdout)["final_alt_m"]), (w1_sim_res.returncode, w1_sim_res.stdout, w1_sim_res.stderr)
    for bad_args, bad_in in w1_sim_cases:
        bp = run_cmd([*py, sim_script, *bad_args], stdin_text=bad_in)
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_args, bp.returncode, bp.stderr)

    for mut in (
        lambda c: c.__setitem__("wiring", None),
        lambda c: c.__setitem__("battery", None),
        lambda c: c.__setitem__("rotors", True),
        lambda c: c["battery"].__setitem__("cells_s", True),
        lambda c: c.__setitem__("avionics_peak_a", -1000.0),
        lambda c: c["battery"].update({"capacity_mah": 1e308, "cells_s": 10000}),
    ):
        bc = json.loads(json.dumps(pt_tpl))
        mut(bc)
        bp = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(bc))
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bp.returncode, bp.stderr)

    for bad_args, bad_in in (
        (["arm", "--length-mm", "100", "--thrust-max-g", "1e-308", "--section", "rect", "--width-mm", "1e50", "--height-mm", "1e50", "--json"], None),
        (["arm", "--length-mm", "100", "--thrust-max-g", "1000", "--section", "tube", "--od-mm", "1e-100", "--id-mm", "0", "--json"], None),
        (["cg", "--config", "-", "--json"], json.dumps([{"name": "a", "mass_g": True, "x_mm": 0, "y_mm": 0, "z_mm": 0}])),
    ):
        bp = run_cmd([*py, arm_script, *bad_args], stdin_text=bad_in)
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_args, bp.returncode, bp.stderr)

    for bad_args in (
        ["trace", "--current-a", "1e-250", "--json"],
        ["i2c", "--bus-cap-pf", "1e-315", "--json"],
        ["shunt", "--current-max-a", "10", "--shunt-mohm", "1e-300", "--amp-gain", "1e-20", "--json"],
        ["divider", "--r-top-ohm", "10000", "--r-bot-ohm", "1000", "--v-max", "25", "--adc-bits", "2000", "--json"],
    ):
        bp = run_cmd([*py, pcb_script, *bad_args])
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_args, bp.returncode, bp.stderr)

    # Wave 2 regressions (P1-01, P1-02): 6-DOF inflow sign & quadratic/ellipsoidal drag invariance
    hw12_proc = run_cmd([*py, sim_script, "sim", "--preset", "quad", "--duration-s", "5.0", "--wind-ms", "12.0", "--gust-ms", "0.0", "--json"])
    assert hw12_proc.returncode == 0, hw12_proc.stderr
    hw12_res = json.loads(hw12_proc.stdout)
    assert hw12_res["stable"] is True, hw12_res
    assert hw12_res["peak_motor_current_a"] < 6.00, hw12_res
    assert hw12_res["peak_motor_torque_nm"] < 0.040, hw12_res

    spec_sim = importlib.util.spec_from_file_location("_w2_uav_sim", sim_script)
    assert spec_sim is not None and spec_sim.loader is not None
    mod_sim = importlib.util.module_from_spec(spec_sim)
    spec_sim.loader.exec_module(mod_sim)
    rot_pitch_down = mod_sim.euler_zyx_to_rot(0.0, math.radians(-11.5), 0.0)
    v_rel_b = mod_sim.mat_t_vec(rot_pitch_down, (12.0, 0.0, 0.0))
    assert v_rel_b[2] < 0.0, v_rel_b
    alpha_pos = math.atan2(max(0.0, -v_rel_b[2]), max(1e-3, math.hypot(v_rel_b[0], v_rel_b[1])))
    assert mod_sim.solve_glauert_vi(5.0, 12.0, alpha_pos) < mod_sim.solve_glauert_vi(5.0, 12.0, 0.0)

    hex_drags = {}
    for wdir in ("0", "45", "90"):
        hp = run_cmd([*py, sim_script, "trim", "--preset", "hex", "--wind-ms", "10", "--wind-dir-deg", wdir, "--json"])
        assert hp.returncode == 0, hp.stderr
        hex_drags[wdir] = json.loads(hp.stdout)["aero"]
    assert hex_drags["0"]["drag_n"] == hex_drags["45"]["drag_n"] == hex_drags["90"]["drag_n"], hex_drags
    assert hex_drags["0"]["tilt_deg"] == hex_drags["45"]["tilt_deg"] == hex_drags["90"]["tilt_deg"], hex_drags

    # Wave 3 regressions: D-01, D-09a/b, D-14a..d, G-05a, D-05, P-04
    ss24 = json.loads(run_cmd([*py, sim_script, "speed-sweep", "--preset", "quad", "--max-speed-ms", "24", "--step-ms", "4", "--json"]).stdout)
    r24 = [row for row in ss24["rows"] if abs(row["airspeed_ms"] - 24.0) < 1e-6][0]
    assert r24["total_power_w"] > r24["drag_n"] * r24["airspeed_ms"], r24
    for fn_neg in (
        lambda: mod_sim.solve_glauert_vi(8.0, 10.0, -0.5),
        lambda: mod_sim.rotor_aero_and_motor(10.0, 1.225, mod_sim.get_preset("quad"), 1.0, 10.0, -0.5, 8.77, 22.2, 21.0),
    ):
        neg_raised = False
        try:
            fn_neg()
        except ValueError:
            neg_raised = True
        assert neg_raised, "Expected ValueError for negative alpha_rad"

    # D-09a: quadratic voltage collapse + final rotor_rows pass matching converged v_bus
    q_col = mod_sim.get_preset("quad")
    q_col["battery"]["chemistry"] = "liion"
    q_col["battery"]["pack_ir_ohm"] = 0.50
    tr_col = mod_sim.solve_static_trim(q_col)
    assert tr_col["verdict"] == "REDESIGN" and any("collapse" in w.lower() for w in tr_col["warnings"]), tr_col
    q_sag_ok = mod_sim.get_preset("quad")
    q_sag_ok["battery"]["pack_ir_ohm"] = 0.08
    tr_sok = mod_sim.solve_static_trim(q_sag_ok)
    exp_vm = round(tr_sok["summary"]["v_bus_nom_sag_v"] * 0.95 - tr_sok["rotors"][0]["v_req_v"], 2)
    assert abs(tr_sok["rotors"][0]["voltage_margin_nom_v"] - exp_vm) <= 0.02, (tr_sok["summary"], tr_sok["rotors"][0])

    # D-09b: --airspeed-ms vs --groundspeed-ms mutual exclusion & true airspeed semantics
    ta = json.loads(run_cmd([*py, sim_script, "trim", "--preset", "quad", "--airspeed-ms", "10", "--wind-ms", "5", "--json"]).stdout)["aero"]
    assert abs(ta["airspeed_ms"] - 10.0) < 1e-6 and abs(ta["groundspeed_ms"] - 5.0) < 1e-6, ta
    bp_both = run_cmd([*py, sim_script, "trim", "--preset", "quad", "--airspeed-ms", "10", "--groundspeed-ms", "10"])
    assert bp_both.returncode != 0

    # D-14a: oblique ZYX pitch/roll exact tilt match
    t45 = json.loads(run_cmd([*py, sim_script, "trim", "--preset", "quad", "--wind-ms", "20", "--wind-dir-deg", "45", "--json"]).stdout)["aero"]
    act_tilt = math.degrees(math.acos(math.cos(math.radians(t45["pitch_deg"])) * math.cos(math.radians(t45["roll_deg"]))))
    assert abs(act_tilt - t45["tilt_deg"]) < 0.15, (t45, act_tilt)

    # D-14b: coaxial pair at dz=34mm excluded from coplanar tip-clearance penalty
    cx_cfg = mod_sim.get_preset("coax")
    for r in cx_cfg["rotors"]:
        r["z_mm"] = -17.0 if r["z_mm"] < 0 else 17.0
    cx_tr = mod_sim.solve_static_trim(cx_cfg)
    assert cx_tr["wake_interference"]["min_tip_clearance_s_over_d"] > -0.5, cx_tr["wake_interference"]

    # D-14c: RK4 stops at step==steps (no extra integration step)
    with tempfile.TemporaryDirectory() as rkd:
        rk_csv = Path(rkd) / "rk4.csv"
        rk_p = run_cmd([*py, sim_script, "sim", "--preset", "quad", "--duration-s", "0.02", "--dt", "0.02", "--csv", str(rk_csv), "--json"])
        assert rk_p.returncode == 0, rk_p.stderr
        rk_lines = rk_csv.read_text(encoding="utf-8").splitlines()
        assert len(rk_lines) == 3 and [ln.split(",")[0] for ln in rk_lines[1:]] == ["0.0", "0.02"], rk_lines

    # G-05a: micro-drone 0.04g no ZeroDivisionError
    q_micro = mod_sim.get_preset("quad")
    q_micro["components"] = [{"name": "micro", "mass_g": 0.04, "x_mm": 0, "y_mm": 0, "z_mm": 0}]
    q_micro["payload"] = {"mass_g": 0.0}
    mp_micro = run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(q_micro))
    assert mp_micro.returncode == 0 and json.loads(mp_micro.stdout)["mass"]["auw_kg"] > 0.0, mp_micro.stderr

    # D-05 + P-04: powertrain_calc quadratic sag collapse, peak sag < CELL_CRIT_V, hover_power_w=0, engine-out TWR
    pt_col = json.loads(ex.stdout)
    pt_col["battery"]["pack_ir_ohm"] = 0.55
    pt_col_r = json.loads(run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_col)).stdout)
    assert pt_col_r["verdict"] == "REDESIGN" and pt_col_r["electrical"]["v_hover_sag_v"] == 0.0, pt_col_r
    pt_pk_crit = json.loads(ex.stdout)
    pt_pk_crit["battery"]["pack_ir_ohm"] = 0.025
    pt_pk_r = json.loads(run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_pk_crit)).stdout)
    assert pt_pk_r["verdict"] == "REDESIGN", pt_pk_r
    pt_zero = json.loads(ex.stdout)
    pt_zero["motor"]["hover_power_w"] = 0.0
    bp_zero = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_zero))
    assert bp_zero.returncode == 2 and "Error:" in bp_zero.stderr
    pt_eo_fail = json.loads(ex.stdout)
    pt_eo_fail["rotors"] = 6
    pt_eo_fail["dry_mass_no_battery_g"] = 6500.0
    pt_eo_fail["motor"]["max_thrust_g"] = 1400.0
    assert json.loads(run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_eo_fail)).stdout)["verdict"] == "REDESIGN"
    pt_eo_warn = json.loads(ex.stdout)
    pt_eo_warn["rotors"] = 6
    pt_eo_warn["dry_mass_no_battery_g"] = 4000.0
    pt_eo_warn["motor"]["max_thrust_g"] = 1400.0
    eo_warn_r = json.loads(run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_eo_warn)).stdout)
    assert eo_warn_r["propulsion"]["motor_out_twr"] < 1.5 and any("1.5:1" in w for w in eo_warn_r["warnings"]), eo_warn_r

    quad_drags = {}
    for wdir in ("0", "45", "90"):
        qp = run_cmd([*py, sim_script, "trim", "--preset", "quad", "--wind-ms", "15", "--wind-dir-deg", wdir, "--json"])
        assert qp.returncode == 0, qp.stderr
        quad_drags[wdir] = json.loads(qp.stdout)["aero"]
    assert quad_drags["0"]["drag_n"] < quad_drags["45"]["drag_n"] < quad_drags["90"]["drag_n"], quad_drags
    assert quad_drags["0"]["tilt_deg"] < quad_drags["45"]["tilt_deg"] < quad_drags["90"]["tilt_deg"], quad_drags

    # Wave 4 regressions (P2-06 optional nulls & P3-01 strict JSON / anti -0.0 across all 5 Phase 1 calculators)
    null_sim = parse_strict_json(run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout, "W4_sim_ex")
    null_sim["battery"]["c_rating_cont"] = None
    null_sim["battery"]["c_rating_burst"] = None
    null_sim["motor"]["tau_s"] = None
    null_sim["motor"]["max_torque_nm"] = None
    null_sim["airframe"]["wheelbase_mm"] = None
    null_sim["airframe"]["cd_area_front_m2"] = None
    null_sim["payload"] = None
    null_sim["environment"]["altitude_m"] = None
    null_sim["environment"]["temp_c"] = None
    ns_trim = run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(null_sim))
    assert ns_trim.returncode == 0, ns_trim.stderr
    parse_strict_json(ns_trim.stdout, "W4_P2_06_trim")
    ns_sim = run_cmd([*py, sim_script, "sim", "--config", "-", "--duration-s", "0.5", "--json"], stdin_text=json.dumps(null_sim))
    assert ns_sim.returncode == 0, ns_sim.stderr
    parse_strict_json(ns_sim.stdout, "W4_P2_06_sim")

    # P3-01: frame_transform, arm_cg_calc, uav_physics_sim, powertrain_calc, pcb_trace_calc
    for ft_args in (
        ["vec", "--from", "ned", "--to", "enu", "--x", "0", "--y", "0", "--z", "0", "--json"],
        ["board-rot", "--id", "12", "--json"],
        ["lla", "--lat0", "0", "--lon0", "0", "--alt0", "100", "--to-local", "--lat", "0", "--lon", "0", "--alt", "100", "--json"],
    ):
        fp = run_cmd([*py, ft_script, *ft_args])
        assert fp.returncode == 0, (ft_args, fp.stderr)
        parse_strict_json(fp.stdout, f"W4_ft_{ft_args[0]}")

    arm_neg0 = run_cmd([*py, arm_script, "cg", "--config", "-", "--json"], stdin_text=json.dumps([
        {"name": "frame", "mass_g": 500.0, "x_mm": -1e-9, "y_mm": -1e-9, "z_mm": -1e-9}
    ]))
    assert arm_neg0.returncode == 0, arm_neg0.stderr
    parse_strict_json(arm_neg0.stdout, "W4_arm_neg0")

    sim_neg0 = run_cmd([*py, sim_script, "trim", "--preset", "quad", "--airspeed-ms", "0.01", "--json"])
    assert sim_neg0.returncode == 0, sim_neg0.stderr
    parse_strict_json(sim_neg0.stdout, "W4_sim_neg0")

    pt_neg0_cfg = json.loads(json.dumps(pt_tpl))
    pt_neg0_cfg["environment"] = {"altitude_m": -0.0, "temp_c": -0.0}
    pt_neg0 = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_neg0_cfg))
    assert pt_neg0.returncode == 0, pt_neg0.stderr
    parse_strict_json(pt_neg0.stdout, "W4_pt_neg0")

    pcb_neg0 = run_cmd([*py, pcb_script, "i2c", "--vol-max", "-0.0", "--json"])
    assert pcb_neg0.returncode == 0, pcb_neg0.stderr
    parse_strict_json(pcb_neg0.stdout, "W4_pcb_neg0")

    # 1.2b: sim --csv refuses overwrite without --force and always refuses symlink destination
    with tempfile.TemporaryDirectory() as sim_td:
        sim_td_p = Path(sim_td)
        reg_csv = sim_td_p / "trace.csv"
        reg_csv.write_text("KEEP_ME\n", encoding="utf-8")
        no_force = run_cmd([*py, sim_script, "sim", "--preset", "quad", "--duration-s", "0.05", "--dt", "0.01", "--csv", str(reg_csv)])
        assert no_force.returncode == 2 and reg_csv.read_text(encoding="utf-8") == "KEEP_ME\n", no_force.stderr
        with_force = run_cmd([*py, sim_script, "sim", "--preset", "quad", "--duration-s", "0.05", "--dt", "0.01", "--csv", str(reg_csv), "--force"])
        assert with_force.returncode == 0 and reg_csv.read_text(encoding="utf-8").startswith("t_s,"), with_force.stderr
        sentinel_sim = sim_td_p / "sentinel_sim.csv"
        sentinel_sim.write_text("DO_NOT_OVERWRITE_SIM\n", encoding="utf-8")
        sym_sim = sim_td_p / "sym_trace.csv"
        sym_sim.symlink_to(sentinel_sim)
        sym_p = run_cmd([*py, sim_script, "sim", "--preset", "quad", "--duration-s", "0.05", "--dt", "0.01", "--csv", str(sym_sim), "--force"])
        assert sym_p.returncode == 2 and sentinel_sim.read_text(encoding="utf-8") == "DO_NOT_OVERWRITE_SIM\n", sym_p.stderr

    # Strict parse of Phase 1 calculator outputs already obtained (parse_constant + anti -0.0)
    for raw_label, raw_out in (
        ("pt_res", pt.stdout), ("pt_hi", pt_hi.stdout), ("cg_res", cg.stdout),
        ("arm_res", arm.stdout), ("tr_res", tr.stdout), ("i2c_res", i2c.stdout),
        ("div_res", div.stdout), ("sh_res", sh.stdout), ("vec", vec.stdout),
        ("q1", q1.stdout), ("e1", e1.stdout), ("br", br.stdout), ("lla1", lla1.stdout),
        ("notch", notch.stdout), ("qt", qt.stdout), ("ps", ps.stdout), ("ss", ss.stdout),
        ("sim6", sim6.stdout),
    ):
        parse_strict_json(raw_out, raw_label)

    # Wave 4 regressions: G-04 (omitted/null sections), G-06 (Python API NaN/bool/enum), 1.2 (10 MB JSON cap)
    spec_sim_w4 = importlib.util.spec_from_file_location("_w4_sim_mod", sim_script)
    assert spec_sim_w4 is not None and spec_sim_w4.loader is not None
    mod_sim_w4 = importlib.util.module_from_spec(spec_sim_w4)
    spec_sim_w4.loader.exec_module(mod_sim_w4)
    no_af = mod_sim_w4.get_preset("quad")
    del no_af["airframe"]
    mod_sim_w4.validate_cfg(no_af)
    assert mod_sim_w4.solve_static_trim(no_af)["feasible"] is True
    assert mod_sim_w4.run_6dof_sim(no_af, duration_s=0.05, dt=0.01, gust_ms=0.0, gust_dir_deg=0.0, gust_start_s=0.0, gust_duration_s=0.0, payload_drop_s=None, csv_path=None)["feasible"] is True
    null_af = mod_sim_w4.get_preset("quad")
    null_af["airframe"] = None
    assert mod_sim_w4.solve_static_trim(null_af)["feasible"] is True

    pt_null_env = json.loads(json.dumps(pt_tpl))
    pt_null_env["environment"] = None
    pt_ne = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_null_env))
    assert pt_ne.returncode == 0, pt_ne.stderr
    parse_strict_json(pt_ne.stdout, "W4_pt_null_env")
    pt_null_bat = json.loads(json.dumps(pt_tpl))
    pt_null_bat["battery"] = None
    pt_nb = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_null_bat))
    assert pt_nb.returncode == 2 and "Traceback" not in pt_nb.stderr and "AttributeError" not in pt_nb.stderr, pt_nb.stderr

    spec_ft_w4 = importlib.util.spec_from_file_location("_w4_ft_mod", ft_script)
    assert spec_ft_w4 is not None and spec_ft_w4.loader is not None
    mod_ft_w4 = importlib.util.module_from_spec(spec_ft_w4)
    spec_ft_w4.loader.exec_module(mod_ft_w4)
    for fn_label, fn_call in (
        ("vec_nan", lambda: mod_ft_w4.convert_vec("ned", "enu", float("nan"), 0.0, 0.0)),
        ("quat_enum", lambda: mod_ft_w4.convert_quat("NED_FRD", "enu_flu", [1.0, 0.0, 0.0, 0.0])),
        ("quat_nan", lambda: mod_ft_w4.convert_quat("ned_frd", "enu_flu", [float("nan"), 0.0, 0.0, 0.0])),
        ("euler_enum", lambda: mod_ft_w4.convert_euler("NED", 0.0, 0.0, 0.0, None)),
        ("euler_nan", lambda: mod_ft_w4.convert_euler("ned_frd", float("inf"), 0.0, 0.0, None)),
        ("b_rot_bool", lambda: mod_ft_w4.lookup_board_rot(True, None)),
        ("lla_nan", lambda: mod_ft_w4.convert_lla(0.0, 0.0, float("nan"), "ned", 0.0, 0.0, 0.0, None, None, None, "to_local")),
        ("lla_mode", lambda: mod_ft_w4.convert_lla(0.0, 0.0, 0.0, "ned", 0.0, 0.0, 0.0, None, None, None, "bad")),
        ("notch_nan", lambda: mod_ft_w4.calc_notch(10000.0, 2, 14, hover_rpm=float("nan"))),
        ("notch_bool", lambda: mod_ft_w4.calc_notch(10000.0, True, 14)),
    ):
        try:
            fn_call()
            raise AssertionError(f"Expected ValueError for {fn_label}")
        except ValueError:
            pass

    spec_arm_w4 = importlib.util.spec_from_file_location("_w4_arm_mod", arm_script)
    assert spec_arm_w4 is not None and spec_arm_w4.loader is not None
    mod_arm_w4 = importlib.util.module_from_spec(spec_arm_w4)
    spec_arm_w4.loader.exec_module(mod_arm_w4)
    for fn_label, fn_call in (
        ("cg_wb_nan", lambda: mod_arm_w4.compute_cg([{"name": "f", "mass_g": 100.0, "x_mm": 0, "y_mm": 0, "z_mm": 0}], wheelbase_mm=float("nan"))),
        ("arm_torque_nan", lambda: mod_arm_w4.compute_arm(150.0, 1500.0, 3.0, "tube", 16.0, 14.0, None, None, 70.0, 500.0, 80.0, 1.55, 10000.0, 2, motor_torque_nm=float("nan"))),
        ("arm_len_nan", lambda: mod_arm_w4.compute_arm(float("nan"), 1500.0, 3.0, "tube", 16.0, 14.0, None, None, 70.0, 500.0, 80.0, 1.55, 10000.0, 2)),
        ("arm_blades_bool", lambda: mod_arm_w4.compute_arm(150.0, 1500.0, 3.0, "tube", 16.0, 14.0, None, None, 70.0, 500.0, 80.0, 1.55, 10000.0, True)),
    ):
        try:
            fn_call()
            raise AssertionError(f"Expected ValueError for {fn_label}")
        except ValueError:
            pass

    # 1.2: 10 MB JSON cap across uav_physics_sim, powertrain_calc, arm_cg_calc
    big_json_bytes = b" " * (10 * 1024 * 1024 + 64) + b"{}"
    with tempfile.TemporaryDirectory() as big_td:
        big_p = Path(big_td) / "big.json"
        big_p.write_bytes(big_json_bytes)
        for label, cmd in (
            ("sim_big", [*py, sim_script, "trim", "--config", str(big_p)]),
            ("pt_big", [*py, pt_script, "--config", str(big_p)]),
            ("arm_big", [*py, arm_script, "cg", "--config", str(big_p)]),
        ):
            bp = run_cmd(cmd)
            assert bp.returncode == 2 and "maximum allowed size" in bp.stderr.lower(), (label, bp.returncode, bp.stderr)


