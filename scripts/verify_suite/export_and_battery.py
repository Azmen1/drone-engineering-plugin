"""Verification checks for UAV exporter (Phase 2) and battery optimizer (Phase 3)."""

from __future__ import annotations

import importlib.util
import json
import math
import re
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

from .common import ROOT, parse_strict_json, run_cmd


def check_uav_exporter() -> None:
    py = [sys.executable, "-B"]
    exp_script = str(ROOT / "skills/flight-software-sitl/scripts/uav_export.py")
    sim_script = str(ROOT / "skills/uav-flight-physics-sim/scripts/uav_physics_sim.py")
    hook_script = str(ROOT / "scripts/safety_hook.py")

    def reject_const(tok: str) -> Any:
        raise AssertionError(f"Non-finite JSON constant in exporter output: {tok}")

    def parse_json_strict(raw: str) -> dict[str, Any]:
        return json.loads(raw, parse_constant=reject_const)

    def parse_px4_params(text: str) -> dict[str, float]:
        out: dict[str, float] = {}
        for line in text.splitlines():
            code = line.split("#", 1)[0].strip()
            if code.startswith("param set-default "):
                parts = code.split()
                assert len(parts) == 4, f"Unexpected PX4 param line: {line!r}"
                out[parts[2]] = float(parts[3])
        return out

    def parse_ardupilot_parm(text: str) -> dict[str, float]:
        out: dict[str, float] = {}
        for line in text.splitlines():
            code = line.split("#", 1)[0].strip()
            if not code:
                continue
            parts = code.split()
            assert len(parts) == 2, f"Unexpected ArduPilot param line: {line!r}"
            out[parts[0]] = float(parts[1])
        return out

    def assert_pd_triangle(ixx: float, iyy: float, izz: float, ixy: float, ixz: float, iyz: float, label: str) -> None:
        d1 = ixx
        d2 = ixx * iyy - ixy * ixy
        d3 = (
            ixx * (iyy * izz - iyz * iyz)
            - ixy * (ixy * izz - iyz * ixz)
            + ixz * (ixy * iyz - iyy * ixz)
        )
        assert d1 > 0.0 and d2 > 0.0 and d3 > 0.0, f"{label}: non-PD tensor ({d1}, {d2}, {d3})"
        assert ixx + iyy >= izz - 1e-12 and ixx + izz >= iyy - 1e-12 and iyy + izz >= ixx - 1e-12, (
            f"{label}: triangle inequality violated ({ixx}, {iyy}, {izz})"
        )

    def assert_no_bad_tokens(xml_text: str, label: str) -> None:
        assert not re.search(r"\b(?:nan|inf|infinity)\b", xml_text, flags=re.IGNORECASE), f"{label}: non-finite token"
        assert not re.search(r"-0\.0+(?:e[+-]?\d+)?\b", xml_text, flags=re.IGNORECASE), f"{label}: negative zero found"

    expected_frames = {"quad": (1, 1), "hex": (2, 0), "coax": (4, 1)}
    quad_px4_text = ""
    quad_parm_text = ""
    quad_sdf_text = ""

    # T1–T5 across quad, hex, coax presets
    for preset in ("quad", "hex", "coax"):
        cfg_proc = run_cmd([*py, sim_script, "example", "--preset", preset])
        assert cfg_proc.returncode == 0, cfg_proc.stderr
        cfg = json.loads(cfg_proc.stdout)
        trim_proc = run_cmd([*py, sim_script, "trim", "--preset", preset, "--json"])
        assert trim_proc.returncode == 0, trim_proc.stderr
        trim = json.loads(trim_proc.stdout)

        exp_proc = run_cmd([*py, exp_script, "--preset", preset, "--format", "all", "--json"])
        assert exp_proc.returncode == 0, exp_proc.stderr
        res = parse_json_strict(exp_proc.stdout)
        arts = res["artifacts"]
        sdf_txt, urdf_txt, px4_txt, parm_txt = arts["sdf"], arts["urdf"], arts["px4"], arts["parm"]
        if preset == "quad":
            quad_px4_text, quad_parm_text, quad_sdf_text = px4_txt, parm_txt, sdf_txt

        # T1: XML well-formedness & schema checks
        assert_no_bad_tokens(sdf_txt, f"{preset}.sdf")
        assert_no_bad_tokens(urdf_txt, f"{preset}.urdf")
        sdf_root = ET.fromstring(sdf_txt)
        urdf_root = ET.fromstring(urdf_txt)
        assert sdf_root.tag == "sdf" and sdf_root.attrib.get("version") == "1.9"
        assert urdf_root.tag == "robot"

        model_el = sdf_root.find("model")
        assert model_el is not None
        plugins = [
            p for p in model_el.findall("plugin")
            if p.attrib.get("name") == "gz::sim::systems::MulticopterMotorModel"
        ]
        active_rotors = [r for r in cfg["rotors"] if r.get("enabled", True)]
        n = len(active_rotors)
        assert len(plugins) == n, f"{preset}: expected {n} motor plugins, got {len(plugins)}"

        # URDF attribute syntax verification
        urdf_links = {lnk.attrib["name"]: lnk for lnk in urdf_root.findall("link")}
        urdf_joints = {jnt.attrib["name"]: jnt for jnt in urdf_root.findall("joint")}
        assert "base_link" in urdf_links and len(urdf_joints) == n
        for jnt in urdf_joints.values():
            assert jnt.attrib.get("type") == "continuous"
            assert jnt.find("origin") is not None and "xyz" in jnt.find("origin").attrib

        # T2: FRD mm -> FLU m conversion (< 1e-9 m)
        sdf_links = {lnk.attrib["name"]: lnk for lnk in model_el.findall("link")}
        for idx, r in enumerate(active_rotors):
            exp_flu = (r["x_mm"] / 1000.0, -r["y_mm"] / 1000.0, -r["z_mm"] / 1000.0)
            pose_el = sdf_links[f"rotor_{idx}"].find("pose")
            assert pose_el is not None and pose_el.attrib.get("relative_to") == "base_link"
            sdf_xyz = [float(v) for v in pose_el.text.split()[:3]]
            urdf_xyz = [float(v) for v in urdf_joints[f"rotor_{idx}_joint"].find("origin").attrib["xyz"].split()]
            for a, b, c in zip(exp_flu, sdf_xyz, urdf_xyz):
                assert abs(a - b) < 1e-9, f"{preset} rotor_{idx} SDF pose mismatch: {a} vs {b}"
                assert abs(a - c) < 1e-9, f"{preset} rotor_{idx} URDF origin mismatch: {a} vs {c}"

        # T3: Mass conservation, CG match, PD + triangle inequality, and full Steiner inertia reconstruction
        base_in = sdf_links["base_link"].find("inertial")
        m_base = float(base_in.findtext("mass"))
        r_base = tuple(float(v) for v in base_in.findtext("pose").split()[:3])
        bi_el = base_in.find("inertia")
        bi = {k: float(bi_el.findtext(k)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
        assert_pd_triangle(bi["ixx"], bi["iyy"], bi["izz"], bi["ixy"], bi["ixz"], bi["iyz"], f"{preset}.sdf base_link")

        # Verify URDF base_link mass & inertia attributes match SDF
        u_base_in = urdf_links["base_link"].find("inertial")
        assert abs(float(u_base_in.find("mass").attrib["value"]) - m_base) < 1e-6
        u_bi = u_base_in.find("inertia").attrib
        assert abs(float(u_bi["ixx"]) - bi["ixx"]) < 1e-6 and abs(float(u_bi["izz"]) - bi["izz"]) < 1e-6

        total_mass = m_base
        weighted_cg = [m_base * r_base[k] for k in range(3)]
        rotor_data_for_steiner: list[tuple[float, tuple[float, float, float], dict[str, float]]] = []
        for idx in range(n):
            r_lnk = sdf_links[f"rotor_{idx}"]
            r_in = r_lnk.find("inertial")
            m_r = float(r_in.findtext("mass"))
            r_pos = tuple(float(v) for v in r_lnk.findtext("pose").split()[:3])
            ri_el = r_in.find("inertia")
            ri = {k: float(ri_el.findtext(k)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
            assert_pd_triangle(ri["ixx"], ri["iyy"], ri["izz"], ri["ixy"], ri["ixz"], ri["iyz"], f"{preset} rotor_{idx}")
            total_mass += m_r
            for k in range(3):
                weighted_cg[k] += m_r * r_pos[k]
            rotor_data_for_steiner.append((m_r, r_pos, ri))

        assert abs(total_mass - trim["mass"]["auw_kg"]) < 1e-6, (preset, total_mass, trim["mass"]["auw_kg"])
        cg_comp = tuple(weighted_cg[k] / total_mass for k in range(3))
        cg_ref_flu = (
            trim["mass"]["cg_mm"]["x"] / 1000.0,
            -trim["mass"]["cg_mm"]["y"] / 1000.0,
            -trim["mass"]["cg_mm"]["z"] / 1000.0,
        )
        for a, b in zip(cg_comp, cg_ref_flu):
            assert abs(a - b) < 1e-6, f"{preset} composite CG mismatch: {cg_comp} vs {cg_ref_flu}"

        def add_steiner(acc: dict[str, float], mass_k: float, pos_k: tuple[float, float, float], local_i: dict[str, float]) -> None:
            dx, dy, dz = pos_k[0] - cg_comp[0], pos_k[1] - cg_comp[1], pos_k[2] - cg_comp[2]
            acc["ixx"] += local_i["ixx"] + mass_k * (dy * dy + dz * dz)
            acc["iyy"] += local_i["iyy"] + mass_k * (dx * dx + dz * dz)
            acc["izz"] += local_i["izz"] + mass_k * (dx * dx + dy * dy)
            acc["ixy"] += local_i["ixy"] - mass_k * dx * dy
            acc["ixz"] += local_i["ixz"] - mass_k * dx * dz
            acc["iyz"] += local_i["iyz"] - mass_k * dy * dz

        i_comp = {"ixx": 0.0, "iyy": 0.0, "izz": 0.0, "ixy": 0.0, "ixz": 0.0, "iyz": 0.0}
        add_steiner(i_comp, m_base, r_base, bi)
        for m_r, r_pos, ri in rotor_data_for_steiner:
            add_steiner(i_comp, m_r, r_pos, ri)

        ref_i = trim["mass"]["inertia_kg_m2"]
        assert abs(i_comp["ixx"] - ref_i["Ixx"]) < 1e-5, (preset, i_comp["ixx"], ref_i["Ixx"])
        assert abs(i_comp["iyy"] - ref_i["Iyy"]) < 1e-5, (preset, i_comp["iyy"], ref_i["Iyy"])
        assert abs(i_comp["izz"] - ref_i["Izz"]) < 1e-5, (preset, i_comp["izz"], ref_i["Izz"])
        assert max(abs(i_comp["ixy"]), abs(i_comp["ixz"]), abs(i_comp["iyz"])) < 1e-5, (preset, i_comp)

        # T4: CW/CCW turning direction & PX4 KM sign + independent trim torque yaw balance
        px4_p = parse_px4_params(px4_txt)
        assert int(px4_p["CA_ROTOR_COUNT"]) == n
        yaw_sum = 0.0
        yaw_trim_sum = 0.0
        for idx, (r, plug) in enumerate(zip(active_rotors, plugins)):
            tdir = plug.findtext("turningDirection")
            km_signed = px4_p[f"CA_ROTOR{idx}_KM"]
            km_sdf = float(plug.findtext("momentConstant"))
            if r["spin"] == 1:
                assert tdir == "ccw" and km_signed > 0.0, (preset, idx, tdir, km_signed)
            else:
                assert tdir == "cw" and km_signed < 0.0, (preset, idx, tdir, km_signed)
            assert abs(abs(km_signed) - km_sdf) < 1e-6
            yaw_sum += km_signed * trim["rotors"][idx]["thrust_n"]
            yaw_trim_sum += r["spin"] * trim["rotors"][idx]["torque_nm"]
        assert abs(yaw_sum) < 1e-3, f"{preset}: unbalanced yaw torque {yaw_sum}"
        assert abs(yaw_trim_sum) < 1e-3, f"{preset}: unbalanced independent trim yaw {yaw_trim_sum}"

        # T5: Physical coherence (k_F, k_M, coax differential, PX4 V/cell, ArduPilot frame & MOT_THST_HOVER)
        p0 = plugins[0]
        k_f = float(p0.findtext("motorConstant"))
        k_m0 = float(p0.findtext("momentConstant"))
        t0 = trim["rotors"][0]["thrust_n"]
        q0 = trim["rotors"][0]["torque_nm"]
        w0 = trim["rotors"][0]["rpm"] * (2.0 * math.pi / 60.0)
        assert abs(k_f * w0 * w0 - t0) / t0 < 1e-2, (preset, k_f * w0 * w0, t0)
        assert abs(k_m0 - (q0 / t0)) < 1e-4, (preset, k_m0, q0 / t0)
        if preset == "coax":
            km_upper = float(plugins[0].findtext("momentConstant"))  # U_FR
            km_lower = float(plugins[4].findtext("momentConstant"))  # L_FR
            assert km_lower > km_upper, (km_upper, km_lower)

        assert 2.5 <= px4_p["BAT1_V_EMPTY"] < px4_p["BAT1_V_CHARGED"] <= 4.5, px4_p
        assert px4_p["BAT1_N_CELLS"] == cfg["battery"]["cells_s"]

        parm_p = parse_ardupilot_parm(parm_txt)
        assert (int(parm_p["FRAME_CLASS"]), int(parm_p["FRAME_TYPE"])) == expected_frames[preset]
        assert parm_p["ARMING_CHECK"] == 1.0
        t_max_local = res["derived_parameters"]["t_max_local_n"]
        mean_t = sum(rr["thrust_n"] for rr in trim["rotors"]) / n
        assert abs(parm_p["MOT_THST_HOVER"] - (mean_t / t_max_local)) < 1e-4, (preset, parm_p["MOT_THST_HOVER"], mean_t / t_max_local)

    # T5b: MOT_THST_HOVER invariance under shifted CG vs centered payload of same mass
    p_centered = parse_ardupilot_parm(
        run_cmd([*py, exp_script, "--preset", "quad", "--format", "parm", "--payload-g", "350", "--payload-x-mm", "0"]).stdout
    )
    p_shifted = parse_ardupilot_parm(
        run_cmd([*py, exp_script, "--preset", "quad", "--format", "parm", "--payload-g", "350", "--payload-x-mm", "80"]).stdout
    )
    assert abs(p_centered["MOT_THST_HOVER"] - p_shifted["MOT_THST_HOVER"]) < 1e-4, (p_centered, p_shifted)

    # T6: Locked-decision SDF comments & --hover-only mode
    p0_def = ET.fromstring(quad_sdf_text).find("model").find("plugin")
    assert float(p0_def.findtext("rotorDragCoefficient")) > 0.0
    assert float(p0_def.findtext("rollingMomentCoefficient")) > 0.0
    for marker in ("Initial estimate", "NASA-20250010439", "arXiv:2106.08015", "near-hover", "forward flight"):
        assert marker in quad_sdf_text, f"Missing comment marker {marker!r} in default SDF"

    hover_proc = run_cmd([*py, exp_script, "--preset", "quad", "--format", "sdf", "--hover-only"])
    assert hover_proc.returncode == 0, hover_proc.stderr
    assert_no_bad_tokens(hover_proc.stdout, "hover-only.sdf")
    p0_hov = ET.fromstring(hover_proc.stdout).find("model").find("plugin")
    assert float(p0_hov.findtext("rotorDragCoefficient")) == 0.0
    assert float(p0_hov.findtext("rollingMomentCoefficient")) == 0.0
    assert "hover-only" in hover_proc.stdout and "NASA-20250010439" in hover_proc.stdout

    # T7: --config - (stdin), --out-dir, and explicit CLI overrides
    quad_ex = run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout
    with tempfile.TemporaryDirectory() as tmpdir:
        ov_proc = run_cmd(
            [
                *py, exp_script,
                "--config", "-",
                "--model-name", "custom_quad_v2",
                "--format", "all",
                "--out-dir", tmpdir,
                "--motor-constant", "4.5e-6",
                "--moment-constant", "0.012",
                "--rotor-drag-coeff", "5.5e-5",
                "--rolling-moment-coeff", "6.2e-7",
                "--time-constant-up", "0.02",
                "--time-constant-down", "0.05",
                "--mot-thst-expo", "0.55",
                "--frame-class", "1",
                "--frame-type", "0",
            ],
            stdin_text=quad_ex,
        )
        assert ov_proc.returncode == 0, ov_proc.stderr
        for ext in (".sdf", ".urdf", ".px4params", ".parm"):
            assert (Path(tmpdir) / f"custom_quad_v2{ext}").is_file(), f"Missing exported file {ext}"

        ov_sdf = (Path(tmpdir) / "custom_quad_v2.sdf").read_text(encoding="utf-8")
        ov_p0 = ET.fromstring(ov_sdf).find("model").find("plugin")
        assert abs(float(ov_p0.findtext("motorConstant")) - 4.5e-6) < 1e-12
        assert abs(float(ov_p0.findtext("momentConstant")) - 0.012) < 1e-9
        assert abs(float(ov_p0.findtext("rotorDragCoefficient")) - 5.5e-5) < 1e-12
        assert abs(float(ov_p0.findtext("rollingMomentCoefficient")) - 6.2e-7) < 1e-13
        assert abs(float(ov_p0.findtext("timeConstantUp")) - 0.02) < 1e-9
        assert abs(float(ov_p0.findtext("timeConstantDown")) - 0.05) < 1e-9
        assert "CLI override" in ov_sdf

        ov_parm = parse_ardupilot_parm((Path(tmpdir) / "custom_quad_v2.parm").read_text(encoding="utf-8"))
        assert int(ov_parm["FRAME_CLASS"]) == 1 and int(ov_parm["FRAME_TYPE"]) == 0
        assert abs(ov_parm["MOT_THST_EXPO"] - 0.55) < 1e-6

    # T8: Phase 1 integration — exported .parm and .px4params must pass safety_hook.py with decision == "allow"
    for fname, content in (("quad.parm", quad_parm_text), ("quad.px4params", quad_px4_text)):
        payload = json.dumps({"toolCall": {"id": "t8", "name": "write_file", "args": {"Path": f"/tmp/{fname}", "Content": content}}})
        hp = run_cmd([*py, hook_script], stdin_text=payload)
        assert hp.returncode == 0, hp.stderr
        hres = parse_json_strict(hp.stdout)
        assert hres["decision"] == "allow", f"safety_hook blocked exported {fname}: {hres}"

    # T9: Clean error rejection (exit 2, no traceback), custom 5-rotor handling, and XML "--" sanitization
    quad_cfg = json.loads(quad_ex)
    quad_disabled = json.loads(quad_ex)
    for r in quad_disabled["rotors"]:
        r["enabled"] = False
    quad_nan = quad_ex.replace('"altitude_m": 100.0', '"altitude_m": NaN')

    five_rotor = json.loads(quad_ex)
    five_rotor["rotors"] = [
        {"id": f"M{i+1}", "x_mm": round(160.0 * math.cos(math.radians(i * 72.0)), 2), "y_mm": round(160.0 * math.sin(math.radians(i * 72.0)), 2), "z_mm": -18.0, "spin": 1 if i % 2 == 0 else -1, "enabled": True}
        for i in range(5)
    ]

    bad_cases: list[tuple[list[str], str | None]] = [
        (["--preset", "quad", "--hover-only", "--rotor-drag-coeff", "1e-5"], None),
        (["--preset", "quad", "--hover-only", "--rolling-moment-coeff", "1e-7"], None),
        (["--preset", "quad", "--rotor-drag-coeff", "nan"], None),
        (["--preset", "quad", "--motor-constant", "inf"], None),
        (["--preset", "quad", "--motor-constant", "0"], None),
        (["--preset", "quad", "--motor-constant", "-1"], None),
        (["--preset", "quad", "--mot-spin-arm", "0.10", "--mot-spin-min", "0.05"], None),
        (["--config", "/nonexistent/uav.json"], None),
        (["--config", "-"], quad_nan),
        (["--config", "-"], json.dumps(quad_disabled)),
        (["--config", "-", "--format", "parm"], json.dumps(five_rotor)),
    ]
    for bad_args, stdin_data in bad_cases:
        bp = run_cmd([*py, exp_script, *bad_args], stdin_text=stdin_data)
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (
            bad_args, bp.returncode, bp.stderr
        )

    # Custom 5-rotor succeeds for --format sdf and with explicit --frame-class/--frame-type
    five_sdf = run_cmd([*py, exp_script, "--config", "-", "--format", "sdf"], stdin_text=json.dumps(five_rotor))
    assert five_sdf.returncode == 0, five_sdf.stderr
    ET.fromstring(five_sdf.stdout)
    five_parm_ov = run_cmd(
        [*py, exp_script, "--config", "-", "--format", "parm", "--frame-class", "1", "--frame-type", "1"],
        stdin_text=json.dumps(five_rotor),
    )
    assert five_parm_ov.returncode == 0, five_parm_ov.stderr

    # XML comment sanitization for names containing "--"
    quad_dash = json.loads(json.dumps(quad_cfg))
    quad_dash["name"] = "Test -- Quad -- X4"
    dash_proc = run_cmd([*py, exp_script, "--config", "-", "--format", "all", "--json"], stdin_text=json.dumps(quad_dash))
    assert dash_proc.returncode == 0, dash_proc.stderr
    dash_arts = parse_json_strict(dash_proc.stdout)["artifacts"]
    ET.fromstring(dash_arts["sdf"])
    ET.fromstring(dash_arts["urdf"])

    # Pre-v2.0.0 hardening: reject bool & out-of-range altitude_m, zero -0.0 in JSON
    for bad_alt in (True, False, 1e308, -1e308, 60000.0, -1000.0):
        bcfg = json.loads(quad_ex)
        bcfg["environment"]["altitude_m"] = bad_alt
        bp = run_cmd([*py, exp_script, "--config", "-", "--format", "parm", "--json"], stdin_text=json.dumps(bcfg))
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (bad_alt, bp.returncode, bp.stderr)
    qjson = run_cmd([*py, exp_script, "--preset", "quad", "--format", "parm", "--json"])
    assert qjson.returncode == 0, qjson.stderr
    assert not re.search(r"(?<!\d)-0\.0+(?!\d)", qjson.stdout), f"Found -0.0 in uav_export JSON:\n{qjson.stdout[:400]}"

    # Wave 2 regression (P1-07): non-finite-like names allowed, newline injection neutralized, strict XML token checks
    for ok_name, ok_model, ok_rotor_id in (
        ("Infinity X4 Drone", None, None),
        ("Banana Quad", None, None),
        ("Infinity", "infinity", "Inf-1"),
    ):
        ncfg = json.loads(quad_ex)
        ncfg["name"] = ok_name
        if ok_rotor_id is not None:
            ncfg["rotors"][0]["id"] = ok_rotor_id
        cmd = [*py, exp_script, "--config", "-", "--format", "all", "--json"]
        if ok_model is not None:
            cmd.extend(["--model-name", ok_model])
        np_ = run_cmd(cmd, stdin_text=json.dumps(ncfg))
        assert np_.returncode == 0, (ok_name, np_.stderr)
        narts = parse_json_strict(np_.stdout)["artifacts"]
        ET.fromstring(narts["sdf"])
        ET.fromstring(narts["urdf"])

    for inj_name, inj_rotor in (
        ("Quad\nARMING_CHECK 0", None),
        ("Quad\r\nCBRK_SUPPLY_CHK 894281", None),
        ("Quad", "M1_FR\nARMING_CHECK 0"),
    ):
        icfg = json.loads(quad_ex)
        icfg["name"] = inj_name
        if inj_rotor is not None:
            icfg["rotors"][0]["id"] = inj_rotor
        ip = run_cmd([*py, exp_script, "--config", "-", "--format", "all", "--json"], stdin_text=json.dumps(icfg))
        assert ip.returncode == 0, (inj_name, inj_rotor, ip.stderr)
        iarts = parse_json_strict(ip.stdout)["artifacts"]
        iparm = parse_ardupilot_parm(iarts["parm"])
        assert iparm["ARMING_CHECK"] == 1.0, iparm
        parse_px4_params(iarts["px4"])
        for fname, content in (("inj.parm", iarts["parm"]), ("inj.px4params", iarts["px4"])):
            payload = json.dumps({"toolCall": {"id": "w2", "name": "write_file", "args": {"Path": f"/tmp/{fname}", "Content": content}}})
            hp = run_cmd([*py, hook_script], stdin_text=payload)
            assert hp.returncode == 0 and parse_json_strict(hp.stdout)["decision"] == "allow", (fname, hp.stdout, hp.stderr)

    spec_exp = importlib.util.spec_from_file_location("_w2_uav_export", exp_script)
    assert spec_exp is not None and spec_exp.loader is not None
    mod_exp = importlib.util.module_from_spec(spec_exp)
    spec_exp.loader.exec_module(mod_exp)
    for bad_xml in (
        "<sdf><mass>nan</mass></sdf>",
        "<sdf><mass>inf</mass></sdf>",
        "<sdf><pose>-0 0 0 0 0 0</pose></sdf>",
        "<sdf><pose>-0.000000 0 0 0 0 0</pose></sdf>",
        '<robot><mass value="inf"/></robot>',
    ):
        raised = False
        try:
            mod_exp._check_xml_clean(bad_xml, "unit")
        except ValueError:
            raised = True
        assert raised, f"_check_xml_clean failed to reject: {bad_xml}"

    # D-10: canonical AP_MotorsMatrix frame detection, spin parity & SERVO1..n order
    hex_cfg = json.loads(run_cmd([*py, sim_script, "example", "--preset", "hex"]).stdout)
    hex_exp = parse_json_strict(run_cmd([*py, exp_script, "--preset", "hex", "--format", "parm", "--json"]).stdout)
    assert hex_exp["ardupilot_frame"]["frame_class"] == 2 and hex_exp["ardupilot_frame"]["frame_type"] == 0
    smap = hex_exp["ardupilot_frame"]["servo_map"]
    assert len(smap) == 6 and [e["servo"] for e in smap] == [1, 2, 3, 4, 5, 6]
    assert [(e["angle_deg"], e["spin"]) for e in smap] == [
        (0.0, -1), (180.0, 1), (240.0, -1), (60.0, 1), (300.0, 1), (120.0, -1),
    ], smap
    assert "SERVO1 ->" in hex_exp["artifacts"]["parm"] and "SERVO6 ->" in hex_exp["artifacts"]["parm"]

    hex_inv = json.loads(json.dumps(hex_cfg))
    for r in hex_inv["rotors"]:
        r["spin"] = -r["spin"]
    assert mod_exp.detect_ardupilot_frame(hex_inv["rotors"]) is None
    q_po = json.loads(quad_ex)
    for r in q_po["rotors"]:
        r["spin"] = -r["spin"]
    assert mod_exp.detect_ardupilot_frame(q_po["rotors"]) is None
    y6_inv = [
        {"id": f"M{i+1}", "x_mm": 200.0 * math.cos(math.radians(a)), "y_mm": 200.0 * math.sin(math.radians(a)), "z_mm": z, "spin": s}
        for i, (a, z, s) in enumerate([(0, -10, 1), (0, 10, -1), (120, -10, 1), (120, 10, -1), (240, -10, 1), (240, 10, -1)])
    ]
    assert mod_exp.detect_ardupilot_frame(y6_inv) is None
    y6a_valid = [
        {"id": "T1", "x_mm": 200.0 * math.cos(math.radians(300)), "y_mm": 200.0 * math.sin(math.radians(300)), "z_mm": -15.0, "spin": -1},
        {"id": "T2", "x_mm": 200.0 * math.cos(math.radians(60)), "y_mm": 200.0 * math.sin(math.radians(60)), "z_mm": -15.0, "spin": 1},
        {"id": "T3", "x_mm": 200.0 * math.cos(math.radians(180)), "y_mm": 200.0 * math.sin(math.radians(180)), "z_mm": -15.0, "spin": 1},
        {"id": "B1", "x_mm": 200.0 * math.cos(math.radians(300)), "y_mm": 200.0 * math.sin(math.radians(300)), "z_mm": 15.0, "spin": 1},
        {"id": "B2", "x_mm": 200.0 * math.cos(math.radians(60)), "y_mm": 200.0 * math.sin(math.radians(60)), "z_mm": 15.0, "spin": -1},
        {"id": "B3", "x_mm": 200.0 * math.cos(math.radians(180)), "y_mm": 200.0 * math.sin(math.radians(180)), "z_mm": 15.0, "spin": -1},
    ]
    assert mod_exp.detect_ardupilot_frame(y6a_valid) == (5, 0, "Y6A")

    # D-23: PX4 rejects >12 rotors (CA_ROTOR0..11) and zero-thrust rotor keeps k_m_est > 0
    r16 = json.loads(quad_ex)
    r16["rotors"] = [
        {"id": f"M{i+1}", "x_mm": 300.0 * math.cos(2.0 * math.pi * i / 16.0),
         "y_mm": 300.0 * math.sin(2.0 * math.pi * i / 16.0), "z_mm": -10.0,
         "spin": 1 if i % 2 == 0 else -1, "enabled": True}
        for i in range(16)
    ]
    p16 = run_cmd([*py, exp_script, "--config", "-", "--format", "px4"], stdin_text=json.dumps(r16))
    assert p16.returncode == 2 and "CA_ROTOR12_" not in p16.stdout and "at most 12 rotors" in p16.stderr, (p16.returncode, p16.stderr)

    # 1.2a: --out-dir refuses overwrite without --force and ALWAYS refuses symlink destinations
    with tempfile.TemporaryDirectory() as otd:
        otd_p = Path(otd)
        out_dir = otd_p / "export_out"
        out_dir.mkdir()
        first_exp = run_cmd([*py, exp_script, "--preset", "quad", "--format", "parm", "--out-dir", str(out_dir), "--json"])
        assert first_exp.returncode == 0, first_exp.stderr
        parm_dest = Path(parse_json_strict(first_exp.stdout)["written_files"]["parm"])
        parm_dest.write_text("KEEP_EXPORT\n", encoding="utf-8")
        no_force_exp = run_cmd([*py, exp_script, "--preset", "quad", "--format", "parm", "--out-dir", str(out_dir)])
        assert no_force_exp.returncode == 2 and parm_dest.read_text(encoding="utf-8") == "KEEP_EXPORT\n", no_force_exp.stderr
        with_force_exp = run_cmd([*py, exp_script, "--preset", "quad", "--format", "parm", "--out-dir", str(out_dir), "--force"])
        assert with_force_exp.returncode == 0 and "ARMING_CHECK 1" in parm_dest.read_text(encoding="utf-8"), with_force_exp.stderr

        sentinel_exp = otd_p / "sentinel_exp.txt"
        sentinel_exp.write_text("DO_NOT_OVERWRITE_EXPORT\n", encoding="utf-8")
        parm_dest.unlink()
        parm_dest.symlink_to(sentinel_exp)
        sym_exp = run_cmd([*py, exp_script, "--preset", "quad", "--format", "parm", "--out-dir", str(out_dir), "--force"])
        assert sym_exp.returncode == 2 and sentinel_exp.read_text(encoding="utf-8") == "DO_NOT_OVERWRITE_EXPORT\n", sym_exp.stderr


def check_battery_optimizer() -> None:
    py = [sys.executable, "-B"]
    bo_script = str(ROOT / "skills/powertrain-budget/scripts/battery_opt.py")
    sim_script = str(ROOT / "skills/uav-flight-physics-sim/scripts/uav_physics_sim.py")
    pt_script = str(ROOT / "skills/powertrain-budget/scripts/powertrain_calc.py")

    def parse_strict(raw: str) -> dict[str, Any]:
        return parse_strict_json(raw, "battery_opt")

    # B1: Catalog & provenance
    ex_schema = parse_strict(run_cmd([*py, bo_script, "example"]).stdout)
    assert ex_schema.get("schema_version") == "1.0", ex_schema.get("schema_version")
    neg0_bo = parse_strict(run_cmd([*py, bo_script, "evaluate", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2", "--temp-c", "-0.001", "--json"]).stdout)
    assert all("-0.0" not in w for w in neg0_bo["candidate"]["warnings"]), neg0_bo["candidate"]["warnings"]
    cat_proc = run_cmd([*py, bo_script, "catalog", "--json"])
    assert cat_proc.returncode == 0, cat_proc.stderr
    cat = parse_strict(cat_proc.stdout)
    cells = {c["id"]: c for c in cat["cells"]}
    expected_ids = {"p45b", "p50b", "p42a", "samsung_50s", "ampace_jp40", "murata_vtc6"}
    assert set(cells.keys()) == expected_ids, set(cells.keys())
    for cid, spec in cells.items():
        assert spec["gray_box_coeffs"] is None, cid
        assert spec["data_status"] == "nominal_reference", cid
        if cid in ("p45b", "p50b"):
            assert spec["provenance"] == "verified_in_roadmap_benchmarks", (cid, spec["provenance"])
        else:
            assert spec["provenance"] == "nominal_public_datasheet_reference", (cid, spec["provenance"])
    assert cells["p45b"]["capacity_mah"] == 4500.0 and cells["p45b"]["i_cont_max_a"] == 45.0
    assert cells["p45b"]["dcir_mohm_25c"] == 15.0 and cells["p45b"]["mass_g"] == 70.0
    assert cells["p50b"]["capacity_mah"] == 5000.0 and cells["p50b"]["i_cont_max_a"] == 60.0
    assert cells["p50b"]["dcir_mohm_25c"] == 12.8 and cells["p50b"]["mass_g"] == 71.0

    # B2: S x P sweep under high load rejects 1P violations and ranks feasible descending
    ex_cfg = parse_strict(run_cmd([*py, bo_script, "example"]).stdout)
    sw_cfg = json.loads(json.dumps(ex_cfg))
    sw_cfg["airframe"]["max_thrust_total_g"] = 12000.0
    sw_cfg["propulsion_power"]["hover_power_prop_ref_w"] = 340.0
    sw_cfg["propulsion_power"]["ref_auw_g"] = 2200.0
    sw_cfg["propulsion_power"]["peak_power_factor"] = 3.0
    sw_cfg["pack"]["s_values"] = [4, 5, 6]
    sw_cfg["pack"]["p_values"] = [1, 2, 3]
    sw_proc = run_cmd([*py, bo_script, "sweep", "--config", "-", "--cell", "p45b,p50b", "--json"], stdin_text=json.dumps(sw_cfg))
    assert sw_proc.returncode == 0, sw_proc.stderr
    sw_res = parse_strict(sw_proc.stdout)
    assert sw_res["model_mode"] == "dcir_fixed"
    assert sw_res["summary"]["evaluated_count"] == 18
    assert sw_res["summary"]["rejected_count"] > 0 and sw_res["summary"]["feasible_count"] > 0
    rej_1p = [c for c in sw_res["rejected_candidates"] if c["parallel_p"] == 1]
    assert len(rej_1p) > 0, "Expected 1P packs to be rejected under high load"
    for r in rej_1p:
        assert r["feasible"] is False and r["verdict"] == "INFEASIBLE" and len(r["rejection_reasons"]) >= 1
        assert r["provenance"] == "verified_in_roadmap_benchmarks"
    feas_times = [c["hover_time_min"] for c in sw_res["feasible_candidates"]]
    assert feas_times == sorted(feas_times, reverse=True), feas_times
    assert sw_res["best_pack"]["pack_id"] == sw_res["feasible_candidates"][0]["pack_id"]

    # B3: Exact electrical, sag, loss, and endurance identities
    ev_proc = run_cmd([
        *py, bo_script, "evaluate",
        "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2",
        "--temp-c", "25", "--interconnect-mohm", "0", "--json",
    ])
    assert ev_proc.returncode == 0, ev_proc.stderr
    c3 = parse_strict(ev_proc.stdout)["candidate"]
    assert abs(c3["r_pack_hover_ohm"] - 0.045) < 1e-9, c3["r_pack_hover_ohm"]
    assert abs(c3["v_load_hover_nom_v"] * c3["i_hover_nom_a"] - c3["p_hover_load_w"]) < 1e-2
    assert abs(c3["v_sag_hover_nom_v"] - c3["i_hover_nom_a"] * c3["r_pack_hover_ohm"]) < 1e-3
    assert abs(c3["p_loss_hover_w"] - (c3["i_hover_nom_a"] ** 2) * c3["r_pack_hover_ohm"]) < 1e-2
    t_alt = ((c3["capacity_eff_mah"] / 1000.0) * 0.80 / c3["i_hover_nom_a"]) * 60.0
    assert abs(c3["hover_time_min"] - t_alt) < 2e-2, (c3["hover_time_min"], t_alt)

    # B4: Thermal derating (25 C vs 0 C vs -20 C) + valid thermal_derating_override
    temps = {}
    for tc in (25, 0, -20):
        tp = run_cmd([*py, bo_script, "evaluate", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2", "--temp-c", str(tc), "--json"])
        assert tp.returncode == 0, tp.stderr
        temps[tc] = parse_strict(tp.stdout)["candidate"]
    assert abs(temps[0]["capacity_eff_mah"] / temps[0]["capacity_nom_mah"] - 0.85) < 1e-3
    cap_ratio_cold = temps[-20]["capacity_eff_mah"] / temps[-20]["capacity_nom_mah"]
    assert 0.75 <= cap_ratio_cold <= 0.80, cap_ratio_cold
    assert temps[-20]["r_pack_hover_ohm"] / temps[25]["r_pack_hover_ohm"] >= 2.0
    assert temps[-20]["v_sag_hover_nom_v"] / temps[25]["v_sag_hover_nom_v"] >= 2.0
    assert temps[-20]["hover_time_min"] < temps[0]["hover_time_min"] < temps[25]["hover_time_min"]

    ov_cfg = json.loads(json.dumps(ex_cfg))
    ov_cfg["battery_model"]["thermal_derating_override"] = {"capacity_factor": 0.90, "dcir_multiplier": 1.80}
    ov_res = parse_strict(run_cmd([*py, bo_script, "evaluate", "--config", "-", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2", "--json"], stdin_text=json.dumps(ov_cfg)).stdout)
    assert abs(ov_res["environment"]["thermal_capacity_factor"] - 0.90) < 1e-6
    assert abs(ov_res["environment"]["thermal_dcir_multiplier"] - 1.80) < 1e-6

    # B5: Gray-box (arXiv:2109.04741) vs DCIR fixed, separate hover/peak R, clamping & extrapolation
    gb_cfg = json.loads(json.dumps(ex_cfg))
    gb_cfg["pack"]["interconnect_mohm"] = 0.0
    gb_cfg["battery_model"]["gray_box"] = {
        "b0_ohm": 0.010,
        "b1_ohm_per_w": 0.0005,
        "b2_ohm_per_ah": -0.001,
        "r_min_ohm": 0.005,
        "calibration_source": "synthetic_verify_test",
        "calibrated_p_cell_range_w": [100.0, 200.0],
    }
    gb_res = parse_strict(run_cmd([*py, bo_script, "evaluate", "--config", "-", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2", "--json"], stdin_text=json.dumps(gb_cfg)).stdout)
    gc = gb_res["candidate"]
    assert gb_res["model_mode"] == "gray_box_2109_04741"
    exp_rh = max(0.010 + 0.0005 * gc["p_cell_hover_w"] - 0.001 * 4.5, 0.005)
    exp_rp = max(0.010 + 0.0005 * gc["p_cell_peak_w"] - 0.001 * 4.5, 0.005)
    assert abs(gc["r_cell_hover_25c_ohm"] - exp_rh) < 1e-5, (gc["r_cell_hover_25c_ohm"], exp_rh)
    assert abs(gc["r_cell_peak_25c_ohm"] - exp_rp) < 1e-5, (gc["r_cell_peak_25c_ohm"], exp_rp)
    assert gc["r_pack_hover_ohm"] != gc["r_pack_peak_ohm"]
    assert gc["v_sag_hover_nom_v"] != c3["v_sag_hover_nom_v"]
    assert any("outside calibrated range" in w for w in gc["warnings"]), gc["warnings"]

    clamp_proc = run_cmd([
        *py, bo_script, "evaluate", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2",
        "--gb-b0", "0.002", "--gb-b1", "0.00001", "--gb-b2", "-0.001", "--gb-r-min", "0.008", "--json",
    ])
    assert clamp_proc.returncode == 0, clamp_proc.stderr
    cc = parse_strict(clamp_proc.stdout)["candidate"]
    assert cc["gray_box_clamped_hover"] is True and cc["gray_box_clamped_peak"] is True
    assert abs(cc["r_cell_hover_25c_ohm"] - 0.008) < 1e-6
    assert any("clamped" in w for w in cc["warnings"]), cc["warnings"]

    # B6: Mass fraction chi*(alpha) optimum & sensitivity
    mt_coupled = parse_strict(run_cmd([
        *py, bo_script, "mass-tradeoff",
        "--cell", "p45b", "--structural-mass-fraction", "0.50",
        "--avionics-power-w", "0", "--ideal-no-sag",
        "--chi-min", "0.05", "--chi-max", "0.48", "--steps", "87", "--json",
    ]).stdout)
    opt_c = mt_coupled["numerical_optimum"]["chi"]
    assert abs(mt_coupled["mass_fraction_analysis"]["chi_analytic_opt"] - (1.0 / 3.0)) < 1e-5
    assert abs(opt_c - (1.0 / 3.0)) <= 0.03, opt_c
    sens_c = mt_coupled["sensitivity_around_opt"]
    assert sens_c["minus_10pct"]["hover_time_min"] < sens_c["at_analytic_opt"]["hover_time_min"]
    assert sens_c["plus_10pct"]["hover_time_min"] < sens_c["at_analytic_opt"]["hover_time_min"]

    mt_fixed = parse_strict(run_cmd([
        *py, bo_script, "mass-tradeoff",
        "--cell", "p45b", "--structural-mass-fraction", "0.0",
        "--avionics-power-w", "0", "--ideal-no-sag",
        "--chi-min", "0.05", "--chi-max", "0.90", "--steps", "86", "--json",
    ]).stdout)
    opt_f = mt_fixed["numerical_optimum"]["chi"]
    assert abs(mt_fixed["mass_fraction_analysis"]["chi_analytic_opt"] - (2.0 / 3.0)) < 1e-5
    assert abs(opt_f - (2.0 / 3.0)) <= 0.03, opt_f
    knee_row = min(mt_fixed["rows"], key=lambda r: abs(r["chi"] - (1.0 / 3.0)))
    assert abs(knee_row["numerical_elasticity"] - 0.50) <= 0.03, knee_row

    # B7: Thermal violation & voltage collapse
    hot_proc = run_cmd([
        *py, bo_script, "evaluate", "--cell", "p45b", "--cells-s", "4", "--parallel-p", "1",
        "--cell-r-th-c-per-w", "80", "--hover-power-ref-w", "600", "--json",
    ])
    assert hot_proc.returncode == 0, hot_proc.stderr
    hc = parse_strict(hot_proc.stdout)["candidate"]
    assert hc["feasible"] is False and hc["est_cell_temp_c"] > 80.0
    assert any("temp" in r.lower() for r in hc["rejection_reasons"]), hc["rejection_reasons"]

    col_proc = run_cmd([
        *py, bo_script, "evaluate", "--cell", "murata_vtc6", "--cells-s", "3", "--parallel-p", "1",
        "--interconnect-mohm", "800", "--hover-power-ref-w", "800", "--json",
    ])
    assert col_proc.returncode == 0, col_proc.stderr
    clc = parse_strict(col_proc.stdout)["candidate"]
    assert clc["feasible"] is False and clc["verdict"] == "INFEASIBLE"
    assert clc["v_load_hover_nom_v"] >= 0.0
    assert any("collapse" in r.lower() for r in clc["rejection_reasons"]), clc["rejection_reasons"]

    # B8: Custom --cell-json (with chemistry fallback for max_temp_c) & text reports
    custom_cell = {
        "id": "custom_lipo_2200",
        "name": "Test Custom LiPo 2200",
        "chemistry": "lipo",
        "capacity_mah": 2200.0,
        "mass_g": 42.0,
        "i_cont_max_a": 55.0,
        "dcir_mohm_25c": 6.5,
        "source": "synthetic_bench_sheet",
    }
    with tempfile.NamedTemporaryFile("w", suffix=".json", encoding="utf-8", delete=False) as tf:
        json.dump(custom_cell, tf)
        custom_path = tf.name
    try:
        cj_proc = run_cmd([*py, bo_script, "evaluate", "--cell-json", custom_path, "--cells-s", "4", "--parallel-p", "1", "--json"])
        assert cj_proc.returncode == 0, cj_proc.stderr
        cj = parse_strict(cj_proc.stdout)["candidate"]
        assert cj["cell_max_temp_c"] == 60.0 and cj["provenance"] == "user_custom_cell"
        txt_proc = run_cmd([*py, bo_script, "evaluate", "--cell-json", custom_path, "--cells-s", "4", "--parallel-p", "1"])
        assert txt_proc.returncode == 0 and "DCIR Fixed" in txt_proc.stdout
        assert "None" not in txt_proc.stdout and not re.search(r"\b(?:nan|inf|infinity)\b", txt_proc.stdout, flags=re.IGNORECASE)
    finally:
        Path(custom_path).unlink(missing_ok=True)

    # B9: Bidirectional integration with uav_physics_sim.py & powertrain_calc.py (incl. -20 C)
    quad_raw = run_cmd([*py, sim_script, "example", "--preset", "quad"]).stdout
    quad_sim = json.loads(quad_raw)
    imp_proc = run_cmd(
        [*py, bo_script, "sweep", "--uav-sim-config", "-", "--cell", "p45b", "--p-min", "1", "--p-max", "3", "--json"],
        stdin_text=quad_raw,
    )
    assert imp_proc.returncode == 0, imp_proc.stderr
    imp_res = parse_strict(imp_proc.stdout)
    meta = imp_res["imported_uav_sim"]
    assert meta["excluded_battery_component"] == "6S 4500mAh LiPo"
    assert meta["excluded_battery_mass_g"] == 620.0
    assert 1.15 < meta["ref_rho_kg_m3"] < 1.23, meta["ref_rho_kg_m3"]
    best_imp = imp_res["best_pack"]
    assert best_imp is not None

    sim_inj = json.loads(quad_raw)
    sim_inj["battery"] = best_imp["compat_battery_blocks"]["uav_physics_sim"]
    for comp in sim_inj["components"]:
        if comp["name"] == "6S 4500mAh LiPo":
            comp["mass_g"] = best_imp["compat_battery_blocks"]["battery_mass_g"]
    trim_proc = run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(sim_inj))
    assert trim_proc.returncode == 0, trim_proc.stderr
    assert parse_strict(trim_proc.stdout)["feasible"] is True

    # Cold -20 C compat block validation in both uav_physics_sim.py and powertrain_calc.py
    imp_cold = parse_strict(run_cmd(
        [*py, bo_script, "sweep", "--uav-sim-config", "-", "--cell", "p50b,ampace_jp40", "--p-min", "2", "--p-max", "3", "--temp-c", "-20", "--json"],
        stdin_text=quad_raw,
    ).stdout)
    cold_best = imp_cold["best_pack"]
    assert cold_best is not None
    cblk = cold_best["compat_battery_blocks"]
    assert "k_C" in cblk["thermal_dod_note"] and cblk["uav_physics_sim"]["dod"] < 0.80

    sim_cold = json.loads(quad_raw)
    sim_cold["battery"] = cblk["uav_physics_sim"]
    for comp in sim_cold["components"]:
        if comp["name"] == "6S 4500mAh LiPo":
            comp["mass_g"] = cblk["battery_mass_g"]
    assert run_cmd([*py, sim_script, "trim", "--config", "-", "--json"], stdin_text=json.dumps(sim_cold)).returncode == 0

    pt_ex = json.loads(run_cmd([*py, pt_script, "--example"]).stdout)
    pt_ex["battery"] = cblk["powertrain_calc"]
    pt_ex["battery_mass_g"] = cblk["battery_mass_g"]
    pt_cold = run_cmd([*py, pt_script, "--config", "-", "--json"], stdin_text=json.dumps(pt_ex))
    assert pt_cold.returncode == 0, pt_cold.stderr

    # B10: Strict error rejection (exit 2, Error: in stderr, no Traceback)
    bad_nan_cfg = json.dumps(ex_cfg).replace("820.0", "NaN", 1)
    bad_partial_gb = json.loads(json.dumps(ex_cfg))
    bad_partial_gb["battery_model"]["gray_box"] = {"b0_ohm": 0.01, "b1_ohm_per_w": 0.001}
    bad_rmin_gb = json.loads(json.dumps(ex_cfg))
    bad_rmin_gb["battery_model"]["gray_box"] = {"b0_ohm": 0.01, "b1_ohm_per_w": 0.0, "b2_ohm_per_ah": 0.0, "r_min_ohm": 0.0}
    bad_alpha_cfg = json.loads(json.dumps(ex_cfg))
    bad_alpha_cfg["airframe"]["structural_mass_fraction"] = 0.9
    bad_therm_partial = json.loads(json.dumps(ex_cfg))
    bad_therm_partial["battery_model"]["thermal_derating_override"] = {"capacity_factor": 0.8}
    bad_therm_rng = json.loads(json.dumps(ex_cfg))
    bad_therm_rng["battery_model"]["thermal_derating_override"] = {"capacity_factor": 1.2, "dcir_multiplier": 1.0}
    bad_no_bat_sim = json.loads(quad_raw)
    bad_no_bat_sim["components"] = [c for c in bad_no_bat_sim["components"] if c["name"] != "6S 4500mAh LiPo"]

    bad_cases: list[tuple[list[str], str | None]] = [
        (["evaluate", "--cell", "p45b", "--temp-c", "nan"], None),
        (["evaluate", "--cell", "p45b", "--temp-c", "inf"], None),
        (["evaluate", "--cell", "p45b", "--temp-c", "-100"], None),
        (["evaluate", "--cell", "p45b", "--dry-mass-g", "-10"], None),
        (["evaluate", "--cell", "p45b", "--dod", "1.5"], None),
        (["evaluate", "--cell", "nonexistent_cell"], None),
        (["evaluate", "--cell", "p45b", "--gb-b0", "0.01"], None),
        (["evaluate", "--cell", "p45b", "--gb-b0", "0.01", "--gb-b1", "0", "--gb-b2", "0", "--gb-r-min", "0"], None),
        (["sweep", "--s-min", "0", "--s-max", "4"], None),
        (["sweep", "--s-min", "6", "--s-max", "4"], None),
        (["sweep", "--config", "/nonexistent/battery.json"], None),
        (["sweep", "--config", "-"], bad_nan_cfg),
        (["sweep", "--config", "-"], "[]"),
        (["sweep", "--config", "-"], json.dumps(bad_partial_gb)),
        (["sweep", "--config", "-"], json.dumps(bad_rmin_gb)),
        (["sweep", "--config", "-"], json.dumps(bad_alpha_cfg)),
        (["sweep", "--config", "-"], json.dumps(bad_therm_partial)),
        (["sweep", "--config", "-"], json.dumps(bad_therm_rng)),
        (["sweep", "--uav-sim-config", "-"], json.dumps(bad_no_bat_sim)),
        (["mass-tradeoff", "--structural-mass-fraction", "-0.1"], None),
        (["mass-tradeoff", "--structural-mass-fraction", "0.9"], None),
        (["mass-tradeoff", "--structural-mass-fraction", "0.5", "--chi-min", "0.1", "--chi-max", "0.5"], None),
        (["mass-tradeoff", "--chi-min", "0.4", "--chi-max", "0.4"], None),
        # Wave 1 regressions (P0-10, P0-11, P1-20)
        (["sweep", "--s-min", "1", "--s-max", "100000000"], None),
        (["mass-tradeoff", "--steps", "100000000"], None),
        (
            ["evaluate", "--config", "-"],
            json.dumps({
                **ex_cfg,
                "propulsion_power": {"mode": "momentum_disk", "rotors": 4, "prop_diameter_in": 1e-200, "coaxial": False, "prop_efficiency": 0.65},
            }),
        ),
        (
            ["evaluate", "--config", "-"],
            json.dumps({
                **ex_cfg,
                "propulsion_power": {"mode": "momentum_disk", "rotors": 4, "prop_diameter_in": 7.0, "coaxial": "false", "prop_efficiency": 0.65},
            }),
        ),
        # Wave 4 (P2-05): switching from momentum_disk to reference_hover requires --ref-mass-g
        (
            ["evaluate", "--config", "-", "--hover-power-ref-w", "250"],
            json.dumps({
                **ex_cfg,
                "propulsion_power": {"mode": "momentum_disk", "rotors": 4, "prop_diameter_in": 10.0, "coaxial": False, "prop_efficiency": 0.65},
            }),
        ),
    ]
    for bad_args, bad_stdin in bad_cases:
        bp = run_cmd([*py, bo_script, *bad_args], stdin_text=bad_stdin)
        assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (
            bad_args, bp.returncode, bp.stderr
        )

    # Wave 4 (P2-05): momentum_disk + --hover-power-ref-w WITH --ref-mass-g succeeds cleanly
    md_ok = run_cmd(
        [*py, bo_script, "evaluate", "--config", "-", "--hover-power-ref-w", "250", "--ref-mass-g", "5000", "--json"],
        stdin_text=json.dumps({
            **ex_cfg,
            "propulsion_power": {"mode": "momentum_disk", "rotors": 4, "prop_diameter_in": 10.0, "coaxial": False, "prop_efficiency": 0.65},
        }),
    )
    assert md_ok.returncode == 0, md_ok.stderr
    parse_strict(md_ok.stdout)

    # Wave 3 regressions: G-03 (Citardauq), D-03 (4000m local OAT & thrust derating), D-09c (h_low & v_bus_min_v)
    spec_bo = importlib.util.spec_from_file_location("_w3_bo_mod", bo_script)
    assert spec_bo is not None and spec_bo.loader is not None
    mod_bo = importlib.util.module_from_spec(spec_bo)
    spec_bo.loader.exec_module(mod_bo)
    cc_res = mod_bo._solve_bus_load(21.6, 1e-18, 220.0)
    assert abs(cc_res["i_a"] - (220.0 / 21.6)) < 1e-6, cc_res

    bo_sl = json.loads(json.dumps(ex_cfg))
    bo_sl["environment"] = {"altitude_m": 0.0, "temp_c": None}
    bo_4k = json.loads(json.dumps(ex_cfg))
    bo_4k["environment"] = {"altitude_m": 4000.0, "temp_c": None}
    d_sl = parse_strict(run_cmd([*py, bo_script, "evaluate", "--config", "-", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2", "--json"], stdin_text=json.dumps(bo_sl)).stdout)
    d_4k = parse_strict(run_cmd([*py, bo_script, "evaluate", "--config", "-", "--cell", "p45b", "--cells-s", "6", "--parallel-p", "2", "--json"], stdin_text=json.dumps(bo_4k)).stdout)
    _, k_r_m11, _ = mod_bo.get_thermal_factors(-11.0)
    assert abs(d_4k["environment"]["temp_local_c"] - (-11.0)) < 1e-6, d_4k["environment"]
    assert abs(d_4k["environment"]["thermal_dcir_multiplier"] - k_r_m11) < 1e-4, d_4k["environment"]
    exp_twr_4k = d_sl["candidate"]["twr"] * (d_4k["environment"]["rho_kg_m3"] / d_sl["environment"]["rho_kg_m3"])
    assert abs(d_4k["candidate"]["twr"] - exp_twr_4k) < 0.02, (d_4k["candidate"]["twr"], exp_twr_4k)

    lipo_cfg_d09 = {
        "airframe": {"dry_mass_no_battery_g": 1000.0, "structural_mass_fraction": 0.0, "v_bus_min_v": 19.0},
        "propulsion_power": {"mode": "reference_hover", "hover_power_prop_ref_w": 500.0, "ref_auw_g": 1777.6, "peak_power_factor": 1.15},
        "environment": {"altitude_m": 0.0, "temp_c": 25.0},
        "pack": {"s_values": [6], "p_values": [1], "interconnect_mohm": 5.0},
    }
    lipo_cell_d09 = {
        "id": "tight_lipo", "name": "Tight LiPo", "chemistry": "lipo",
        "capacity_mah": 5000.0, "mass_g": 120.0, "i_cont_max_a": 26.5, "dcir_mohm_25c": 12.0, "source": "QA",
    }
    with tempfile.TemporaryDirectory() as d09_td:
        cp_d09 = Path(d09_td) / "bo.json"
        cjp_d09 = Path(d09_td) / "c.json"
        cp_d09.write_text(json.dumps(lipo_cfg_d09), encoding="utf-8")
        cjp_d09.write_text(json.dumps(lipo_cell_d09), encoding="utf-8")
        d09_r = parse_strict(run_cmd([
            *py, bo_script, "evaluate", "--config", str(cp_d09), "--cell-json", str(cjp_d09),
            "--cell", "tight_lipo", "--cells-s", "6", "--parallel-p", "1", "--json",
        ]).stdout)["candidate"]
        assert d09_r["feasible"] is False, d09_r
        assert any("low soc" in r.lower() and "continuous rating" in r.lower() for r in d09_r["rejection_reasons"]), d09_r["rejection_reasons"]
        assert any("v_bus_min_v" in r.lower() for r in d09_r["rejection_reasons"]), d09_r["rejection_reasons"]

    # Wave 4 regressions: G-04b/c, G-05b, G-07c, CLI overrides, MAX_PACK_CELLS, 50k sweep cap, 10 MB JSON cap
    exp_script = str(ROOT / "skills/flight-software-sitl/scripts/uav_export.py")
    sim_script = str(ROOT / "skills/uav-flight-physics-sim/scripts/uav_physics_sim.py")
    spec_sim = importlib.util.spec_from_file_location("_w4_exp_sim", sim_script)
    assert spec_sim is not None and spec_sim.loader is not None
    sim_mod = importlib.util.module_from_spec(spec_sim)
    spec_sim.loader.exec_module(sim_mod)

    q_env_null = sim_mod.get_preset("quad")
    q_env_null["environment"] = None
    p_en = run_cmd([*py, exp_script, "--config", "-", "--format", "sdf"], stdin_text=json.dumps(q_env_null))
    assert p_en.returncode == 0 and "<sdf" in p_en.stdout, p_en.stderr

    q_bat_null = sim_mod.get_preset("quad")
    q_bat_null["battery"] = None
    p_bn = run_cmd([*py, exp_script, "--config", "-", "--format", "sdf"], stdin_text=json.dumps(q_bat_null))
    assert p_bn.returncode == 2 and "Traceback" not in p_bn.stderr and "AttributeError" not in p_bn.stderr, p_bn.stderr

    p_mc = run_cmd([*py, exp_script, "--preset", "quad", "--format", "sdf", "--moment-constant", "1e-7"])
    assert p_mc.returncode == 0 and "<momentConstant>1.000000e-07</momentConstant>" in p_mc.stdout, p_mc.stderr
    q_micro_004 = sim_mod.get_preset("quad")
    q_micro_004["components"] = [{"name": "micro", "mass_g": 0.04, "x_mm": 0.0, "y_mm": 0.0, "z_mm": 0.0}]
    q_micro_004["payload"] = {"mass_g": 0.0}
    r_004 = sim_mod.solve_static_trim(q_micro_004)
    assert r_004["mass"]["auw_kg"] > 0.0, r_004["mass"]

    q_micro = sim_mod.get_preset("quad")
    q_micro["components"] = [{"name": "micro", "mass_g": 5.0, "x_mm": 0.0, "y_mm": 0.0, "z_mm": 0.0, "dims_mm": [20.0, 20.0, 5.0]}]
    q_micro["payload"] = {"mass_g": 0.0}
    p_micro = run_cmd([*py, exp_script, "--config", "-", "--format", "sdf"], stdin_text=json.dumps(q_micro))
    assert p_micro.returncode == 0, p_micro.stderr
    micro_root = ET.fromstring(p_micro.stdout)
    assert float(micro_root.find(".//link[@name='base_link']/inertial/mass").text) > 0.0
    assert float(micro_root.find(".//link[@name='base_link']/inertial/inertia/ixx").text) > 0.0
    r0_mass_txt = micro_root.find(".//link[@name='rotor_0']/inertial/mass").text
    assert "e-" in r0_mass_txt and float(r0_mass_txt) > 0.0, r0_mass_txt

    q_pl_null = sim_mod.get_preset("quad")
    q_pl_null["payload"] = None
    q_pl_null["battery"]["cells_s"] = 4
    with tempfile.TemporaryDirectory() as w4_td:
        sp_pl = Path(w4_td) / "pl_null.json"
        sp_pl.write_text(json.dumps(q_pl_null), encoding="utf-8")
        p_bpn = run_cmd([*py, bo_script, "evaluate", "--uav-sim-config", str(sp_pl), "--cell", "p45b", "--json"])
        assert p_bpn.returncode == 0, p_bpn.stderr
        d_bpn = parse_strict(p_bpn.stdout)["candidate"]
        assert d_bpn["cells_s"] == 4, d_bpn

    for dbl_args in (
        ["sweep", "--config", "-", "--cell-json", "-"],
        ["sweep", "--config", "-", "--from-log-json", "-"],
    ):
        p_2in = run_cmd([*py, bo_script, *dbl_args], stdin_text="{}")
        assert p_2in.returncode == 2 and "only one" in p_2in.stderr.lower(), (dbl_args, p_2in.returncode, p_2in.stderr)

    p_maxs = run_cmd([*py, bo_script, "evaluate", "--cell", "p45b", "--cells-s", "65", "--parallel-p", "1"])
    assert p_maxs.returncode == 2 and "<= 64" in p_maxs.stderr, p_maxs.stderr

    cont_cfg = json.loads(json.dumps(ex_cfg))
    cont_cfg["airframe"]["dry_contingency_pct"] = 10.0
    d_cont = parse_strict(run_cmd(
        [*py, bo_script, "evaluate", "--config", "-", "--cell", "p45b", "--dry-mass-g", "1000", "--json"],
        stdin_text=json.dumps(cont_cfg),
    ).stdout)["candidate"]
    exp_auw_10 = 1100.0 + cont_cfg["airframe"].get("payload_mass_g", 0.0) + d_cont["pack_mass_g"]
    # coupled structural_mass_fraction applies to total AUW
    alpha_c = cont_cfg["airframe"]["structural_mass_fraction"]
    assert abs(d_cont["auw_g"] - (exp_auw_10 / (1.0 - alpha_c))) < 0.2, d_cont

    # 50k sweep candidate cap (30 cells * 40 S * 50 P = 60,000 > 50,000)
    many_cells = [
        {**lipo_cell_d09, "id": f"c_{i}", "name": f"Cell {i}"}
        for i in range(30)
    ]
    many_cfg = {
        **ex_cfg,
        "pack": {
            "s_values": list(range(1, 41)),
            "p_values": list(range(1, 51)),
        },
    }
    with tempfile.TemporaryDirectory() as cap_td:
        cp_cap = Path(cap_td) / "many.json"
        cj_cap = Path(cap_td) / "cells.json"
        cp_cap.write_text(json.dumps(many_cfg), encoding="utf-8")
        cj_cap.write_text(json.dumps(many_cells), encoding="utf-8")
        p_cap = run_cmd([*py, bo_script, "sweep", "--config", str(cp_cap), "--cell-json", str(cj_cap), "--cell", "all"])
        assert p_cap.returncode == 2 and "50000" in p_cap.stderr, (p_cap.returncode, p_cap.stderr)

        big_p = Path(cap_td) / "big.json"
        big_p.write_bytes(b" " * (10 * 1024 * 1024 + 64) + b"{}")
        for label, cmd in (
            ("exp_big", [*py, exp_script, "--config", str(big_p), "--format", "sdf"]),
            ("bo_big", [*py, bo_script, "sweep", "--config", str(big_p)]),
        ):
            bp = run_cmd(cmd)
            assert bp.returncode == 2 and "maximum allowed size" in bp.stderr.lower(), (label, bp.returncode, bp.stderr)


