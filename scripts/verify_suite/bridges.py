"""End-to-end cross-skill integration bridge checks."""

from __future__ import annotations

import json
import math
import sys
import tempfile
from pathlib import Path

from .common import ROOT, parse_strict_json, run_cmd


def check_cross_skill_bridges() -> None:
    py = [sys.executable, "-B"]
    la_script = str(ROOT / "skills/flight-log-analysis/scripts/log_analyzer.py")
    bo_script = str(ROOT / "skills/powertrain-budget/scripts/battery_opt.py")
    sim_script = str(ROOT / "skills/uav-flight-physics-sim/scripts/uav_physics_sim.py")
    fw_script = str(ROOT / "skills/fixed-wing-vtol/scripts/fixed_wing_vtol.py")
    pt_script = str(ROOT / "skills/powertrain-budget/scripts/powertrain_calc.py")
    arm_script = str(ROOT / "skills/structural-airframe-analysis/scripts/arm_cg_calc.py")

    with tempfile.TemporaryDirectory() as tmp:
        td = Path(tmp)
        # E2E 1: log_analyzer.py -> battery_opt.py (--from-log-json & --cell-dcir-mohm)
        rows = ["time_s,volt,curr"]
        for i in range(60):
            t = i * 0.2
            curr = 10.0 + (15.0 if (i // 10) % 2 == 1 else 0.0)
            volt = 24.6 - 0.060 * curr  # 6S2P pack_ir=0.060 ohm -> cell_dcir=20.0 mOhm
            rows.append(f"{t:.2f},{volt:.4f},{curr:.2f}")
        csv_text = "\n".join(rows) + "\n"

        la_an = run_cmd([*py, la_script, "analyze", "--csv", "-", "--cells-s", "6", "--cells-p", "2", "--json"], stdin_text=csv_text)
        assert la_an.returncode == 0, la_an.stderr
        la_an_data = parse_strict_json(la_an.stdout, "CS_la_an")
        compat = la_an_data["subsystems"]["battery"]["battery_opt_compat"]
        assert compat["dcir_mohm_25c"] == compat["cell_dcir_est_mohm"]
        assert compat["cells_s"] == 6 and compat["parallel_p"] == 2 and compat["model_mode"] == "dcir_fixed"
        assert abs(compat["dcir_mohm_25c"] - 20.0) < 0.5, compat

        la_bat = run_cmd([*py, la_script, "battery", "--csv", "-", "--cells-s", "6", "--cells-p", "2", "--json"], stdin_text=csv_text)
        assert la_bat.returncode == 0, la_bat.stderr
        parse_strict_json(la_bat.stdout, "CS_la_bat")

        log_json_p = td / "la_analyze.json"
        log_json_p.write_text(la_an.stdout, encoding="utf-8")
        bat_json_p = td / "la_battery.json"
        bat_json_p.write_text(la_bat.stdout, encoding="utf-8")

        for label, jp in (("analyze", log_json_p), ("battery", bat_json_p)):
            bo_p = run_cmd([
                *py, bo_script, "evaluate", "--from-log-json", str(jp),
                "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2",
                "--temp-c", "25", "--interconnect-mohm", "0", "--json",
            ])
            assert bo_p.returncode == 0, (label, bo_p.stderr)
            bo_d = parse_strict_json(bo_p.stdout, f"CS_bo_from_{label}")
            meta = bo_d["imported_flight_log"]
            assert meta["source_cells_s"] == 6 and meta["source_parallel_p"] == 2, meta
            assert abs(meta["dcir_mohm_used"] - 20.0) < 0.5, meta
            assert abs(bo_d["candidate"]["r_cell_hover_25c_ohm"] - compat["cell_r_ohm"]) < 1e-4, bo_d["candidate"]
            assert abs(bo_d["candidate"]["r_pack_hover_ohm"] - compat["pack_ir_ohm"]) < 1e-3, bo_d["candidate"]

        bo_cli = run_cmd([
            *py, bo_script, "evaluate", "--cell-dcir-mohm", str(compat["dcir_mohm_25c"]),
            "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2",
            "--temp-c", "25", "--interconnect-mohm", "0", "--json",
        ])
        assert bo_cli.returncode == 0, bo_cli.stderr
        bo_cli_d = parse_strict_json(bo_cli.stdout, "CS_bo_cli_dcir")
        assert abs(bo_cli_d["candidate"]["r_cell_hover_25c_ohm"] - compat["cell_r_ohm"]) < 1e-4

        # D-04 bridge: log_analyzer (0 C measured pack_ir=0.0675, cell=22.5 mOhm) -> battery_opt
        log_0c_p = td / "flight_0c.json"
        log_0c_p.write_text(json.dumps({
            "subsystems": {"battery": {"battery_opt_compat": {
                "model_mode": "dcir_fixed",
                "cells_s": 6,
                "parallel_p": 2,
                "pack_ir_ohm": 0.0675,
                "cell_r_ohm": 0.0225,
                "cell_dcir_est_mohm": 22.5,
                "dcir_mohm_25c": 22.5,
            }}}
        }), encoding="utf-8")
        bo_0c_raw = run_cmd([
            *py, bo_script, "evaluate", "--from-log-json", str(log_0c_p),
            "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2",
            "--temp-c", "0", "--json",
        ])
        assert bo_0c_raw.returncode == 0, bo_0c_raw.stderr
        bo_0c = parse_strict_json(bo_0c_raw.stdout, "CS_bo_0c_eff")
        assert abs(bo_0c["candidate"]["r_cell_hover_eff_ohm"] - 0.0225) < 1e-6, bo_0c["candidate"]
        assert abs(bo_0c["candidate"]["r_pack_hover_ohm"] - 0.0675) < 1e-6, bo_0c["candidate"]
        assert bo_0c["imported_flight_log"]["interconnect_mohm_zeroed"] is True

        bo_0c_norm_raw = run_cmd([
            *py, bo_script, "evaluate", "--from-log-json", str(log_0c_p),
            "--log-temp-c", "0", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2",
            "--temp-c", "25", "--interconnect-mohm", "0", "--json",
        ])
        assert bo_0c_norm_raw.returncode == 0, bo_0c_norm_raw.stderr
        bo_0c_norm = parse_strict_json(bo_0c_norm_raw.stdout, "CS_bo_0c_norm")
        assert abs(bo_0c_norm["candidate"]["r_cell_hover_eff_ohm"] - 0.015) < 1e-6, bo_0c_norm["candidate"]
        assert bo_0c_norm["imported_flight_log"]["dcir_normalized_to_25c"] is True

        gb_cell_p = td / "gb_cell.json"
        gb_cell_p.write_text(json.dumps({
            "id": "custom_gb",
            "name": "Custom GB",
            "chemistry": "liion",
            "capacity_mah": 4500.0,
            "mass_g": 70.0,
            "i_cont_max_a": 45.0,
            "dcir_mohm_25c": 15.0,
            "source": "QA test",
            "gray_box_coeffs": {"b0_ohm": 0.015, "b1_ohm_per_w": 0.0001, "b2_ohm_per_ah": 0.05, "r_min_ohm": 0.005},
        }), encoding="utf-8")
        for bargs_d04 in (
            ["sweep", "--from-log-json", str(log_0c_p), "--cell", "p45b,ampace_jp40", "--temp-c", "25"],
            ["evaluate", "--from-log-json", str(log_0c_p), "--cell-json", str(gb_cell_p), "--cell", "custom_gb", "--cells-s", "6", "--parallel-p", "2", "--temp-c", "25"],
        ):
            bp_d04 = run_cmd([*py, bo_script, *bargs_d04])
            assert bp_d04.returncode == 2 and "Error:" in bp_d04.stderr and "Traceback" not in bp_d04.stderr, (bargs_d04, bp_d04.returncode, bp_d04.stderr)

        # Fail-closed negative tests for --from-log-json & --cell-dcir-mohm
        la_nocells = run_cmd([*py, la_script, "battery", "--csv", "-", "--json"], stdin_text=csv_text)
        assert la_nocells.returncode == 0, la_nocells.stderr
        nocells_p = td / "la_nocells.json"
        nocells_p.write_text(la_nocells.stdout, encoding="utf-8")
        bad_utf8_p = td / "bad_utf8.json"
        bad_utf8_p.write_bytes(b"\xff\xfe{bad")
        for bargs, bstdin in (
            (["evaluate", "--from-log-json", str(nocells_p), "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2"], None),
            (["evaluate", "--cell-dcir-mohm", "0", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2"], None),
            (["evaluate", "--cell-dcir-mohm", "nan", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2"], None),
            (["evaluate", "--cell-dcir-mohm", "15", "--gb-b0", "0.01", "--gb-b1", "0", "--gb-b2", "0", "--gb-r-min", "0.005"], None),
            (["evaluate", "--config", "-", "--from-log-json", "-", "--cell", "p45b"], "{}"),
            (["evaluate", "--from-log-json", str(bad_utf8_p), "--cell", "p45b"], None),
        ):
            bp = run_cmd([*py, bo_script, *bargs], stdin_text=bstdin)
            assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (
                bargs, bp.returncode, bp.stderr
            )

        # E2E 2: battery_opt.py -> uav_physics_sim.py & fixed_wing_vtol.py & powertrain_calc.py
        ev = parse_strict_json(
            run_cmd([*py, bo_script, "evaluate", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2", "--json"]).stdout,
            "CS_bo_compat",
        )
        cblk = ev["candidate"]["compat_battery_blocks"]
        assert cblk["uav_physics_sim"]["c_rating_burst"] == cblk["powertrain_calc"]["c_rating_burst"], cblk
        assert set(cblk["fixed_wing_vtol"].keys()) == {"cells_s", "v_nom_per_cell_v", "capacity_mah", "dod", "c_rating_cont"}

        qp_cfg = parse_strict_json(run_cmd([*py, fw_script, "example", "--preset", "quadplane_mapping"]).stdout, "CS_fw_ex")
        qp_cfg["battery"] = cblk["fixed_wing_vtol"]
        fw_out = run_cmd([*py, fw_script, "analyze", "--config", "-", "--json"], stdin_text=json.dumps(qp_cfg))
        assert fw_out.returncode == 0, fw_out.stderr
        parse_strict_json(fw_out.stdout, "CS_fw_injected")

        sim_cfg = parse_strict_json(run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout, "CS_sim_ex")
        sim_cfg["battery"] = cblk["uav_physics_sim"]
        sim_out = run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(sim_cfg))
        assert sim_out.returncode == 0, sim_out.stderr
        parse_strict_json(sim_out.stdout, "CS_sim_injected")

        pt_cfg = parse_strict_json(run_cmd([*py, pt_script, "--example"]).stdout, "CS_pt_ex")
        pt_cfg["battery"] = cblk["powertrain_calc"]
        pt_cfg["battery_mass_g"] = cblk["battery_mass_g"]
        pt_out = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_cfg))
        assert pt_out.returncode == 0, pt_out.stderr
        parse_strict_json(pt_out.stdout, "CS_pt_injected")

        # E2E 3: arm_cg_calc.py <-> uav_physics_sim.py (mass, 3D CG, MoI & FRD sign parity)
        arm_ex_d = parse_strict_json(run_cmd([*py, arm_script, "cg", "--example", "--json"]).stdout, "CS_arm_ex")
        arm_ex_p = run_cmd([*py, arm_script, "cg", "--config", "-", "--json"], stdin_text=json.dumps(arm_ex_d))
        assert arm_ex_p.returncode == 0, arm_ex_p.stderr
        arm_ex_res = parse_strict_json(arm_ex_p.stdout, "CS_arm_ex_res")
        assert arm_ex_res["coordinate_frame"] == "FRD", arm_ex_res
        quad_raw_ex = parse_strict_json(run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout, "CS_q_raw")
        for label_z, comps_z in (("arm", arm_ex_d), ("sim", quad_raw_ex["components"])):
            assert all(c["z_mm"] < 0.0 for c in comps_z if "Motor+Prop" in c["name"]), (label_z, comps_z)
            assert [c["z_mm"] for c in comps_z if "Battery" in c["name"] or "LiPo" in c["name"]][0] < 0.0, (label_z, comps_z)
            assert [c["z_mm"] for c in comps_z if "FC" in c["name"]][0] < 0.0, (label_z, comps_z)
        assert [c["z_mm"] for c in arm_ex_d if "Camera" in c["name"]][0] > 0.0
        assert quad_raw_ex["payload"]["z_mm"] > 0.0

        quad_ex = json.loads(json.dumps(quad_raw_ex))
        quad_ex["payload"] = {"mass_g": 0.0}
        arm_p = run_cmd(
            [*py, arm_script, "cg", "--config", "-", "--wheelbase-mm", "310", "--json"],
            stdin_text=json.dumps(quad_ex["components"]),
        )
        assert arm_p.returncode == 0, arm_p.stderr
        arm_d = parse_strict_json(arm_p.stdout, "CS_arm_cg")
        sim_tr = parse_strict_json(
            run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(quad_ex)).stdout,
            "CS_sim_cg",
        )["mass"]
        assert abs(arm_d["total_mass_g"] - sim_tr["auw_g"]) < 0.1, (arm_d["total_mass_g"], sim_tr["auw_g"])
        for ax in ("x", "y", "z"):
            assert abs(arm_d["cg_mm"][ax] - sim_tr["cg_mm"][ax]) < 0.05, (ax, arm_d["cg_mm"], sim_tr["cg_mm"])
        for ik in ("Ixx", "Iyy", "Izz"):
            assert abs(arm_d["inertia_kg_m2"][ik] - sim_tr["inertia_kg_m2"][ik]) < 1e-4, (ik, arm_d["inertia_kg_m2"], sim_tr["inertia_kg_m2"])

