"""Verification checks for flight log analyzer and binary decoders (Phase 6a + 6b)."""

from __future__ import annotations

import json
import math
import re
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

from .common import ROOT, parse_strict_json, run_cmd


def check_flight_log_analysis() -> None:
    py = [sys.executable, "-B"]
    la_script = str(ROOT / "skills/flight-log-analysis/scripts/log_analyzer.py")
    neg_zero_re = re.compile(r"-0\.0+(?:e[+-]?\d+)?\b", flags=re.IGNORECASE)

    def reject_const(tok: str) -> Any:
        raise AssertionError(f"Non-finite JSON constant in log_analyzer output: {tok}")

    def parse_strict(raw: str, label: str = "json") -> dict[str, Any]:
        assert not neg_zero_re.search(raw), f"{label}: negative zero found in JSON output"
        return json.loads(raw, parse_constant=reject_const)

    def run_json(args: list[str], label: str, stdin_text: str | None = None) -> dict[str, Any]:
        proc = run_cmd([*py, la_script, *args], stdin_text=stdin_text)
        assert proc.returncode == 0, f"{label} failed ({proc.returncode}): {proc.stderr}"
        return parse_strict(proc.stdout, label)

    def write_csv(path: Path, header: str, rows: list[str]) -> Path:
        path.write_text(header + "\n" + "\n".join(rows) + "\n", encoding="utf-8")
        return path

    # Simple deterministic LCG pseudo-noise helper (zero external deps, reproducible)
    def lcg_noise(n: int, amp: float, seed: int = 12345) -> list[float]:
        state = seed
        out: list[float] = []
        for _ in range(n):
            state = (1103515245 * state + 12345) & 0x7FFFFFFF
            out.append(amp * ((state / 0x3FFFFFFF) - 1.0))
        return out

    with tempfile.TemporaryDirectory() as tmp:
        td = Path(tmp)

        # FL1: Nominal healthy unified CSV (all 7 subsystems PASS, quiet gyro tone below amp gate)
        hdr_all = (
            "time_s,gyro_x,gyro_y,gyro_z,rpm,vibe_x,vibe_y,vibe_z,clip_0,"
            "volt,curr,XKF4.SV,XKF4.SP,XKF4.SH,XKF4.SM,XKF4.FS,"
            "RCOU.C1,RCOU.C2,RCOU.C3,RCOU.C4,hdop,nsats,fix_type,rc_rssi,rc_failsafe"
        )
        n_fl1 = 1024
        fs_fl1 = 500.0
        noise_fl1 = lcg_noise(n_fl1, 0.004, seed=42)
        rows_fl1: list[str] = []
        for i in range(n_fl1):
            t = i / fs_fl1
            # Weak 0.03 rad/s residual tone: high SNR vs low noise floor, MUST NOT trigger CAUTION
            gx = 0.03 * math.sin(2.0 * math.pi * 80.0 * t) + noise_fl1[i]
            gy = 0.01 * math.cos(2.0 * math.pi * 80.0 * t) + noise_fl1[(i + 17) % n_fl1]
            gz = 0.005 * noise_fl1[(i + 31) % n_fl1]
            curr = 14.0 + 6.0 * (1.0 if ((i // 128) % 2 == 1) else 0.0)
            volt = 24.6 - 0.040 * curr
            rows_fl1.append(
                f"{t:.6f},{gx:.6f},{gy:.6f},{gz:.6f},4800,5.5,5.2,5.8,0,"
                f"{volt:.4f},{curr:.2f},0.18,0.15,0.12,0.10,0,"
                f"1420,1425,1418,1422,0.9,14,3,95,0"
            )
        fl1_csv = write_csv(td / "fl1_nominal.csv", hdr_all, rows_fl1)
        fl1 = run_json(
            ["analyze", "--csv", str(fl1_csv), "--cells-s", "6", "--chemistry", "lipo", "--fft-size", "512", "--json"],
            "FL1_nominal",
        )
        assert fl1["verdict"] == "PASS" and fl1["flight_ready"] is True, fl1["subsystem_summary"]
        for k, st in fl1["subsystem_summary"].items():
            assert st == "PASS", (k, st, fl1["diagnostics"])

        # FL2: Moderate vibe (22), critical vibe (36), and low vibe (8) + reset-proof clipping (0->3->0->2)
        def make_vibe_csv(name: str, v_amp: float, clips: list[int]) -> Path:
            rows = [f"{i * 0.05:.3f},{v_amp:.2f},{v_amp * 0.8:.2f},{v_amp * 0.9:.2f},{clips[i]}" for i in range(len(clips))]
            return write_csv(td / name, "time_s,vibe_x,vibe_y,vibe_z,clip_0", rows)

        v22 = run_json(["analyze", "--csv", str(make_vibe_csv("v22.csv", 22.0, [0] * 20)), "--json"], "FL2_v22")
        assert v22["subsystems"]["vibe"]["status"] == "CAUTION" and v22["verdict"] == "CAUTION"

        v36 = run_json(["analyze", "--csv", str(make_vibe_csv("v36.csv", 36.0, [0] * 20)), "--json"], "FL2_v36")
        assert v36["subsystems"]["vibe"]["status"] == "FAIL" and v36["flight_ready"] is False

        clips_reset = [0, 0, 1, 3, 3, 0, 0, 2, 2, 2]
        vc = run_json(["analyze", "--csv", str(make_vibe_csv("vclip.csv", 8.0, clips_reset)), "--json"], "FL2_clip_reset")
        vb_c = vc["subsystems"]["vibe"]
        assert vb_c["status"] == "FAIL" and vc["flight_ready"] is False
        assert vb_c["clip_reset_detected"] is True
        assert vb_c["clip_delta_total"] == 5, vb_c
        assert any(d["priority"] == "CRITICAL" and d["code"] == "VIBE_CLIP_DETECTED" for d in vc["diagnostics"])

        # FL3: Pure-stdlib FFT verification
        # (a) 120 Hz @ 1000 Hz with deterministic noise
        n_a = 2048
        fs_a = 1000.0
        nz_a = lcg_noise(n_a, 0.03, seed=77)
        rows_a = [
            f"{i / fs_a:.6f},{0.45 * math.sin(2.0 * math.pi * 120.0 * i / fs_a) + nz_a[i]:.6f},0.0,0.0"
            for i in range(n_a)
        ]
        f3a_csv = write_csv(td / "fl3a.csv", "time_s,gyro_x,gyro_y,gyro_z", rows_a)
        f3a = run_json(["fft", "--csv", str(f3a_csv), "--fft-size", "1024", "--json"], "FL3a_120hz")
        top_a = f3a["fft"]["dominant_peaks"][0]
        assert abs(top_a["freq_hz"] - 120.0) < 0.5, top_a
        assert top_a["snr_db"] > 20.0, top_a
        pr_a = f3a["fft"]["axes"]["gyro_x"]["parseval_ratio"]
        assert 0.7 < pr_a < 1.3, pr_a

        # (b) Off-bin 123.4 Hz parabolic interpolation accuracy (< 0.3 Hz)
        rows_b = [
            f"{i / fs_a:.6f},{0.40 * math.sin(2.0 * math.pi * 123.4 * i / fs_a) + nz_a[i] * 0.3:.6f},0.0,0.0"
            for i in range(n_a)
        ]
        f3b_csv = write_csv(td / "fl3b.csv", "time_s,gyro_x,gyro_y,gyro_z", rows_b)
        f3b = run_json(["fft", "--csv", str(f3b_csv), "--fft-size", "1024", "--json"], "FL3b_offbin")
        assert abs(f3b["fft"]["dominant_peaks"][0]["freq_hz"] - 123.4) < 0.3, f3b["fft"]["dominant_peaks"][0]

        # (c) Noiseless pure sinusoid (verifies LOG_FLOOR & |denom|>1e-12 guards)
        rows_c = [
            f"{i / fs_a:.6f},{0.30 * math.sin(2.0 * math.pi * 125.0 * i / fs_a):.6f},0.0,0.0"
            for i in range(1024)
        ]
        f3c_csv = write_csv(td / "fl3c.csv", "time_s,gyro_x,gyro_y,gyro_z", rows_c)
        f3c = run_json(["fft", "--csv", str(f3c_csv), "--fft-size", "1024", "--json"], "FL3c_noiseless")
        assert abs(f3c["fft"]["dominant_peaks"][0]["freq_hz"] - 125.0) < 0.5

        # (d) Harmonics 1x=90 Hz, 2x=180 Hz, 8x=720 Hz @ 2000 Hz + rpm=5400
        n_d = 2048
        fs_d = 2000.0
        nz_d = lcg_noise(n_d, 0.015, seed=99)
        rows_d: list[str] = []
        for i in range(n_d):
            t = i / fs_d
            sig = (
                0.35 * math.sin(2.0 * math.pi * 90.0 * t)
                + 0.22 * math.sin(2.0 * math.pi * 180.0 * t)
                + 0.14 * math.sin(2.0 * math.pi * 720.0 * t)
                + nz_d[i]
            )
            rows_d.append(f"{t:.6f},{sig:.6f},0.0,0.0,5400")
        f3d_csv = write_csv(td / "fl3d.csv", "time_s,gyro_x,gyro_y,gyro_z,rpm", rows_d)
        f3d = run_json(["fft", "--csv", str(f3d_csv), "--fft-size", "1024", "--json"], "FL3d_harmonics")
        labels_d = {p["harmonic_label"] for p in f3d["fft"]["dominant_peaks"]}
        assert {"1x", "2x", "8x"}.issubset(labels_d), labels_d
        assert f3d["fft"]["interactional_harmonics_detected"] == ["2x", "8x"], f3d["fft"]
        assert any("2308.04326" in d["message"] for d in f3d["diagnostics"])
        ap_rec = f3d["fft"]["notch_recommendations"]["ardupilot"]
        px_rec = f3d["fft"]["notch_recommendations"]["px4"]
        assert ap_rec["INS_HNTCH_MODE"] == 3 and "2606.19929" in ap_rec["mode_rationale"]
        assert abs(ap_rec["INS_HNTCH_REF"] - 1.0) < 1e-6, ap_rec
        assert abs(ap_rec["INS_HNTCH_FREQ"] - 45.0) < 0.2, ap_rec
        assert ap_rec["INS_HNTCH_HMNCS"] == 131, ap_rec
        assert abs(px_rec["IMU_GYRO_NF0_FRQ"] - 90.0) < 0.2

        # FL4: Battery (a) SoC-detrended pack_ir=0.040 Ohm + no silent 6S + non-positive IR guard; (b) 6S deep sag; (c) constant current
        rows_b4a: list[str] = []
        for i in range(40):
            t = i * 0.5  # 19.5 s span >= 5 s
            curr = 5.0 + 40.0 * (1.0 if ((i // 4) % 2 == 1) else 0.25 if (i % 4 == 0) else 0.0)
            volt = 25.0 - 0.040 * curr - 0.005 * t
            rows_b4a.append(f"{t:.2f},{volt:.5f},{curr:.2f}")
        b4a_csv = write_csv(td / "fl4a.csv", "time_s,volt,curr", rows_b4a)
        b4a_no_s = run_json(["battery", "--csv", str(b4a_csv), "--json"], "FL4a_no_cells")
        bt_a = b4a_no_s["battery"]
        assert bt_a["pack_ir_estimable"] is True
        assert bt_a["pack_ir_method"] == "ols_soc_detrended", bt_a
        assert abs(bt_a["pack_ir_ohm"] - 0.040) < 0.002, bt_a
        assert bt_a["r_squared"] > 0.95, bt_a
        assert bt_a["battery_opt_compat"]["cell_dcir_est_mohm"] is None
        b4a_6s = run_json(["battery", "--csv", str(b4a_csv), "--cells-s", "6", "--json"], "FL4a_6s")
        assert abs(b4a_6s["battery"]["battery_opt_compat"]["cell_dcir_est_mohm"] - (0.040 * 1000.0 / 6.0)) < 0.5

        # Negative IR fixture (voltage rising with current) -> CAUTION & withheld from battery_opt_compat
        rows_neg = [f"{i * 0.5:.2f},{22.0 + 0.02 * (10.0 + (i % 2) * 20.0):.4f},{10.0 + (i % 2) * 20.0:.2f}" for i in range(20)]
        b4neg = run_json(["battery", "--csv", str(write_csv(td / "fl4neg.csv", "time_s,volt,curr", rows_neg)), "--cells-s", "6", "--json"], "FL4_neg_ir")
        assert b4neg["battery"]["status"] == "CAUTION"
        assert b4neg["battery"]["battery_opt_compat"]["pack_ir_ohm"] is None
        assert b4neg["battery"]["battery_opt_compat"]["cell_dcir_est_mohm"] is None

        # (b) 6S deep sag (19.2 V -> 3.20 V/cell < 3.30 V/cell)
        rows_b4b = [f"{i * 0.5:.2f},{22.0 if i < 10 else 19.2:.3f},{15.0 + (i % 3) * 5.0:.2f}" for i in range(20)]
        b4b = run_json(["battery", "--csv", str(write_csv(td / "fl4b.csv", "time_s,volt,curr", rows_b4b)), "--cells-s", "6", "--chemistry", "lipo", "--json"], "FL4b_sag")
        assert b4b["battery"]["status"] == "FAIL" and abs(b4b["battery"]["v_per_cell_min_v"] - 3.2) < 1e-4

        # (c) Constant current (std == 0)
        rows_b4c = [f"{i * 0.5:.2f},23.5,18.0" for i in range(20)]
        b4c = run_json(["battery", "--csv", str(write_csv(td / "fl4c.csv", "time_s,volt,curr", rows_b4c)), "--json"], "FL4c_const_i")
        assert b4c["battery"]["pack_ir_estimable"] is False and b4c["battery"]["pack_ir_ohm"] is None

        # FL5: EKF innovation spike & motor saturation/asymmetry
        rows_fl5 = []
        for i in range(20):
            c1 = 1990 if i < 5 else 1720
            sv = 1.35 if i == 10 else 0.2
            rows_fl5.append(f"{i * 0.1:.2f},{sv},0.1,0.1,0.1,0,{c1},1350,1360,1355")
        fl5 = run_json(
            ["analyze", "--csv", str(write_csv(td / "fl5.csv", "time_s,XKF4.SV,XKF4.SP,XKF4.SH,XKF4.SM,XKF4.FS,RCOU.C1,RCOU.C2,RCOU.C3,RCOU.C4", rows_fl5)), "--json"],
            "FL5_ekf_mot",
        )
        assert fl5["subsystems"]["ekf"]["status"] == "FAIL"
        assert fl5["subsystems"]["motors"]["status"] == "FAIL"
        assert any(d["subsystem"] == "ekf" and "vel_ratio" in d["message"] for d in fl5["diagnostics"])
        assert any(d["subsystem"] == "motors" and "mot_1" in d["message"] for d in fl5["diagnostics"])

        # FL6: GNSS degradation & RC failsafe
        rows_fl6 = [f"{i * 0.2:.2f},4.2,5,2,15,1" for i in range(10)]
        fl6 = run_json(
            ["analyze", "--csv", str(write_csv(td / "fl6.csv", "time_s,hdop,nsats,fix_type,rc_rssi,rc_failsafe", rows_fl6)), "--json"],
            "FL6_gnss_rc",
        )
        assert fl6["subsystems"]["gnss"]["status"] == "FAIL"
        assert fl6["subsystems"]["rc"]["status"] == "FAIL"
        assert fl6["flight_ready"] is False

        # FL7: Multi-CSV --csv-dir equivalence, windowing (--t-start/--t-end), and jitter + gap + duplicate dt==0 resampling
        mdir = td / "multi"
        mdir.mkdir()
        write_csv(mdir / "imu.csv", "time_s,gyro_x,gyro_y,gyro_z", [f"{i / 200.0:.6f},{0.02 * math.sin(2.0 * math.pi * 20.0 * i / 200.0):.6f},0,0" for i in range(256)])
        write_csv(mdir / "vibe.csv", "time_s,vibe_x,vibe_y,vibe_z,clip_0", [f"{i * 0.05:.3f},6.0,5.5,5.8,0" for i in range(26)])
        write_csv(mdir / "bat.csv", "time_s,volt,curr", [f"{i * 0.05:.3f},{24.5 - 0.04 * (10 + (i % 2) * 10):.4f},{10 + (i % 2) * 10:.2f}" for i in range(26)])
        fl7_dir = run_json(["analyze", "--csv-dir", str(mdir), "--fft-size", "128", "--json"], "FL7_dir")
        assert fl7_dir["input_summary"]["mode"] == "multi_csv"
        assert fl7_dir["subsystems"]["vibe"]["status"] == "PASS"
        assert abs(fl7_dir["subsystems"]["battery"]["pack_ir_ohm"] - 0.040) < 0.002

        fl7_win = run_json(["analyze", "--csv-dir", str(mdir), "--t-start", "0.2", "--t-end", "0.8", "--json"], "FL7_win")
        assert fl7_win["input_summary"]["duration_s"] <= 0.61

        # Nonuniform timestamps with jitter > 10%, gap, and duplicate dt == 0 timestamps
        rows_jit: list[str] = []
        t_cur = 0.0
        for i in range(180):
            if i == 10 or i == 50:
                pass  # duplicate timestamp dt == 0
            elif i == 140:
                t_cur += 0.05  # gap
            else:
                t_cur += 0.004 if (i % 2 == 0) else 0.006  # 20% jitter around 0.005 s
            val = 0.30 * math.sin(2.0 * math.pi * 40.0 * t_cur)
            rows_jit.append(f"{t_cur:.6f},{val:.6f},0.0,0.0")
        fl7_jit = run_json(["fft", "--csv", str(write_csv(td / "fl7_jit.csv", "time_s,gyro_x,gyro_y,gyro_z", rows_jit)), "--fft-size", "128", "--json"], "FL7_jitter")
        assert fl7_jit["fft"]["resampled"] is True
        assert fl7_jit["fft"]["duplicate_timestamps"] >= 2
        assert fl7_jit["fft"]["status"] in ("CAUTION", "FAIL")
        assert any(d["code"] == "FFT_TIMING_JITTER" for d in fl7_jit["diagnostics"])

        # FL8: thresholds catalog provenance & CLI / --config overrides
        thr_cat = run_json(["thresholds", "--json"], "FL8_thr")
        for k, meta in thr_cat["thresholds"].items():
            assert meta["provenance"] in ("verified_reference", "initial_estimate"), (k, meta)
            assert meta.get("unit") and meta.get("formula"), (k, meta)
        v35_csv = make_vibe_csv("v35.csv", 35.0, [0] * 10)
        fl8_cli = run_json(["analyze", "--csv", str(v35_csv), "--vibe-fail-ms2", "40", "--json"], "FL8_cli_ovr")
        assert fl8_cli["subsystems"]["vibe"]["status"] == "CAUTION"
        cfg_file = td / "ovr.json"
        cfg_file.write_text(json.dumps({"vibe_fail_ms2": 40.0, "vibe_caution_ms2": 38.0}), encoding="utf-8")
        fl8_cfg = run_json(["analyze", "--csv", str(v35_csv), "--config", str(cfg_file), "--json"], "FL8_cfg_ovr")
        assert fl8_cfg["subsystems"]["vibe"]["status"] == "PASS"

        # FL9: Human-readable text output & example --csv-template pipe (N=16 < 64 -> NOT_PRESENT)
        tpl = run_cmd([*py, la_script, "example", "--csv-template"])
        assert tpl.returncode == 0, tpl.stderr
        fl9_pipe = run_json(["analyze", "--csv", "-", "--json"], "FL9_pipe", stdin_text=tpl.stdout)
        assert fl9_pipe["subsystems"]["fft"]["status"] == "NOT_PRESENT", fl9_pipe["subsystems"]["fft"]

        for sub_args in (
            ["analyze", "--csv", str(fl1_csv), "--cells-s", "6", "--fft-size", "512"],
            ["fft", "--csv", str(f3d_csv), "--fft-size", "1024"],
            ["battery", "--csv", str(b4a_csv), "--cells-s", "6"],
            ["thresholds"],
            ["example"],
        ):
            tp = run_cmd([*py, la_script, *sub_args])
            assert tp.returncode == 0, (sub_args, tp.stderr)
            assert "None" not in tp.stdout
            assert not neg_zero_re.search(tp.stdout), f"Negative zero in text output for {sub_args}"
            assert not re.search(r"\b(?:nan|inf|infinity)\b", tp.stdout, flags=re.IGNORECASE), sub_args

        # FL10: Clean exit-2 rejection for binary stubs, corruption, conflicts & invalid CLI
        ulg_stub = td / "flight.ulg"
        ulg_stub.write_bytes(b"ULog\x01\x12\x35\x00\x00\x00\x00\x00\x00\x00\x00\x00")
        bin_stub = td / "flight.bin"
        bin_stub.write_bytes(b"\xa3\x95\x80" + b"\x00" * 16)
        ragged = write_csv(td / "ragged.csv", "time_s,vibe_x", ["0.0,5.0", "0.1"])
        open_q = td / "open_quote.csv"
        open_q.write_text('time_s,vibe_x\n0.0,"5.0\n', encoding="utf-8")
        nan_csv = write_csv(td / "nan.csv", "time_s,vibe_x", ["0.0,5.0", "0.1,NaN"])
        inf_csv = write_csv(td / "inf.csv", "time_s,vibe_x", ["0.0,5.0", "0.1,inf"])
        str_csv = write_csv(td / "str.csv", "time_s,vibe_x", ["0.0,5.0", "0.1,abc"])
        empty_csv = td / "empty.csv"
        empty_csv.write_text("", encoding="utf-8")
        hdr_only = td / "hdr_only.csv"
        hdr_only.write_text("time_s,vibe_x\n", encoding="utf-8")
        no_ts = write_csv(td / "no_ts.csv", "vibe_x,vibe_y", ["5.0,6.0", "5.1,6.1"])
        back_ts = write_csv(td / "back_ts.csv", "time_s,vibe_x", ["0.0,5.0", "0.2,5.1", "0.1,5.2"])
        zero_dur = write_csv(td / "zero_dur.csv", "time_s,vibe_x", ["1.0,5.0", "1.0,5.2"])

        bad_cases: list[tuple[list[str], str]] = [
            (["analyze", "--csv", str(ulg_stub)], "--log"),
            (["analyze", "--csv", str(bin_stub)], "--log"),
            (["analyze", "--csv", str(ragged)], "Truncated"),
            (["analyze", "--csv", str(open_q)], "CSV"),
            (["analyze", "--csv", str(nan_csv)], "Non-finite"),
            (["analyze", "--csv", str(inf_csv)], "Non-finite"),
            (["analyze", "--csv", str(str_csv)], "Invalid numeric"),
            (["analyze", "--csv", str(empty_csv)], "empty"),
            (["analyze", "--csv", str(hdr_only)], "zero data"),
            (["analyze", "--csv", str(no_ts)], "timestamp"),
            (["analyze", "--csv", str(back_ts)], "Regressive"),
            (["analyze", "--csv", str(zero_dur)], "Zero-duration"),
            (["analyze", "--csv", str(fl1_csv), "--csv-dir", str(mdir)], "mutually exclusive"),
            (["analyze", "--csv", str(fl1_csv), "--t-start", "1.0", "--t-end", "1.0"], "t-start"),
            (["analyze", "--csv", str(fl1_csv), "--motor-pwm-min", "2000", "--motor-pwm-max", "1000"], "motor-pwm-min"),
            (["analyze", "--csv", str(fl1_csv), "--fft-size", "300"], "power of 2"),
            (["analyze", "--csv", str(fl1_csv), "--vibe-caution-ms2", "40", "--vibe-fail-ms2", "20"], "Inverted"),
            (["analyze", "--csv", str(td / "missing.csv")], "not found"),
            (["analyze", "--csv", str(fl1_csv), "--max-rows", "5"], "max-rows"),
        ]
        for bad_args, expected_hint in bad_cases:
            bp = run_cmd([*py, la_script, *bad_args])
            assert bp.returncode == 2 and "Error:" in bp.stderr and "Traceback" not in bp.stderr, (
                bad_args, bp.returncode, bp.stderr
            )
            assert expected_hint.lower() in bp.stderr.lower(), (bad_args, expected_hint, bp.stderr)

        # ------------------------------------------------------------------
        # Phase 6b: Pure-struct.pack binary fixture builders (zero committed binaries)
        # ------------------------------------------------------------------
        def run_bytes(args: list[str], data: bytes) -> subprocess.CompletedProcess[bytes]:
            return subprocess.run(
                [*py, la_script, *args],
                input=data,
                capture_output=True,
                check=False,
            )

        def ulog_msg(mtype: str, payload: bytes) -> bytes:
            return struct.pack("<HB", len(payload), ord(mtype)) + payload

        def ulog_hdr(version: int = 1, start_ts_us: int = 0) -> bytes:
            return struct.pack("<7sBQ", b"ULog\x01\x12\x35", version, start_ts_us)

        def ulog_b(compat: bytes = b"\x00" * 8, incompat: bytes = b"\x00" * 8, offsets: tuple[int, int, int] = (0, 0, 0)) -> bytes:
            return ulog_msg("B", compat + incompat + struct.pack("<3Q", *offsets))

        def ulog_f(msg_name: str, fields_def: str) -> bytes:
            return ulog_msg("F", f"{msg_name}:{fields_def}".encode("utf-8"))

        def ulog_a(multi_id: int, msg_id: int, msg_name: str) -> bytes:
            return ulog_msg("A", struct.pack("<BH", multi_id, msg_id) + msg_name.encode("utf-8"))

        def ulog_d(msg_id: int, data: bytes) -> bytes:
            return ulog_msg("D", struct.pack("<H", msg_id) + data)

        def df_fmt(type_id: int, length: int, name: str, fmt_str: str, cols: str) -> bytes:
            return b"\xa3\x95\x80" + struct.pack(
                "<BB4s16s64s",
                type_id,
                length,
                name.encode("ascii"),
                fmt_str.encode("ascii"),
                cols.encode("ascii"),
            )

        def df_msg(type_id: int, payload: bytes) -> bytes:
            return bytes((0xA3, 0x95, type_id)) + payload

        def assert_bad_bin(args: list[str], expected_hint: str, stdin_bytes: bytes | None = None) -> None:
            if stdin_bytes is not None:
                bp_b = run_bytes(args, stdin_bytes)
                rc = bp_b.returncode
                err = bp_b.stderr.decode("utf-8", errors="replace")
            else:
                bp_t = run_cmd([*py, la_script, *args])
                rc = bp_t.returncode
                err = bp_t.stderr
            assert rc == 2 and "Error:" in err and "Traceback" not in err, (args, rc, err)
            assert expected_hint.lower() in err.lower(), (args, expected_hint, err)

        # Common ULog format definitions (exercises trailing ';', char[16], nested struct array, trailing _padding0)
        ulg_common_defs = [
            ulog_f("esc_report", "uint64_t timestamp;float esc_rpm;float esc_voltage;"),
            ulog_f("esc_status", "uint64_t timestamp;uint8_t esc_count;char[16] label;esc_report[4] esc;uint8_t[4] _padding0;"),
            ulog_f("sensor_gyro", "uint64_t timestamp;float x;float y;float z;uint8_t[4] _padding0;"),
            ulog_f("vehicle_imu_status", "uint64_t timestamp;uint32_t[3] accel_clipping;float accel_vibration_metric;"),
            ulog_f("battery_status", "uint64_t timestamp;float voltage_filtered_v;float current_filtered_a;"),
            ulog_f("estimator_status", "uint64_t timestamp;float vel_test_ratio;float pos_test_ratio;float hgt_test_ratio;float mag_test_ratio;uint32_t filter_fault_flags;"),
            ulog_f("actuator_outputs", "uint64_t timestamp;uint32_t noutputs;float[16] output;"),
            ulog_f("actuator_motors", "uint64_t timestamp;float[12] control;"),
            ulog_f("vehicle_gps_position", "uint64_t timestamp;float hdop;uint8_t satellites_used;uint8_t fix_type;"),
            ulog_f("input_rc", "uint64_t timestamp;int32_t rssi;bool rc_failsafe;bool rc_lost;"),
        ]

        # FL11: (a) Nominal 7/7 PASS ULog vs equivalent CSV
        nan_f = float("nan")
        n_u11 = 512
        fs_u11 = 500.0
        nz_u11 = lcg_noise(n_u11, 0.004, seed=42)
        u11_chunks = [ulog_hdr(1, 0), ulog_b(), *ulg_common_defs]
        u11_chunks.extend([
            ulog_a(0, 1, "sensor_gyro"),
            ulog_a(0, 2, "esc_status"),
            ulog_a(0, 3, "vehicle_imu_status"),
            ulog_a(0, 4, "battery_status"),
            ulog_a(0, 5, "estimator_status"),
            ulog_a(0, 6, "actuator_outputs"),
            ulog_a(0, 7, "vehicle_gps_position"),
            ulog_a(0, 8, "input_rc"),
        ])
        csv_u11_rows: list[str] = []
        label16 = b"quad_esc_test".ljust(16, b"\x00")
        for i in range(n_u11):
            t = i / fs_u11
            ts_us = int(round(t * 1e6))
            gx = 0.03 * math.sin(2.0 * math.pi * 80.0 * t) + nz_u11[i]
            gy = 0.01 * math.cos(2.0 * math.pi * 80.0 * t) + nz_u11[(i + 17) % n_u11]
            gz = 0.005 * nz_u11[(i + 31) % n_u11]
            # Strip trailing _padding0 (4 bytes) on sensor_gyro to verify stripped_size acceptance
            u11_chunks.append(ulog_d(1, struct.pack("<Qfff", ts_us, gx, gy, gz)))
            if i % 16 == 0:
                esc_payload = struct.pack("<QB16s", ts_us, 4, label16)
                for _ in range(4):
                    esc_payload += struct.pack("<Qff", ts_us, 4800.0, 24.0)
                esc_payload += b"\x00" * 4  # include trailing _padding0 to verify full_size acceptance
                u11_chunks.append(ulog_d(2, esc_payload))
                u11_chunks.append(ulog_d(3, struct.pack("<QIIIf", ts_us, 0, 0, 0, 5.4)))
                curr = 14.0 + 6.0 * (1.0 if ((i // 64) % 2 == 1) else 0.0)
                volt = 24.6 - 0.040 * curr
                u11_chunks.append(ulog_d(4, struct.pack("<Qff", ts_us, volt, curr)))
                u11_chunks.append(ulog_d(5, struct.pack("<QffffI", ts_us, 0.18, 0.15, 0.12, 0.10, 0)))
                outs = [1420.0, 1425.0, 1418.0, 1422.0] + [nan_f] * 12
                u11_chunks.append(ulog_d(6, struct.pack("<QI16f", ts_us, 4, *outs)))
                u11_chunks.append(ulog_d(7, struct.pack("<QfBB", ts_us, 0.9, 14, 3)))
                u11_chunks.append(ulog_d(8, struct.pack("<QiBB", ts_us, 95, 0, 0)))
            else:
                curr = 14.0 + 6.0 * (1.0 if ((i // 64) % 2 == 1) else 0.0)
                volt = 24.6 - 0.040 * curr
            csv_u11_rows.append(
                f"{t:.6f},{gx:.6f},{gy:.6f},{gz:.6f},4800,5.4,0,{volt:.4f},{curr:.2f},"
                f"0.18,0.15,0.12,0.10,0,1420,1425,1418,1422,0.9,14,3,95,0"
            )
        # Also add one disarmed actuator_outputs row with noutputs=0 (must be skipped safely)
        u11_chunks.append(ulog_d(6, struct.pack("<QI16f", int(round((n_u11 / fs_u11) * 1e6)), 0, *([nan_f] * 16))))

        u11_path = td / "fl11_nominal.ulg"
        u11_path.write_bytes(b"".join(u11_chunks))
        u11_csv_path = write_csv(
            td / "fl11_nominal.csv",
            "time_s,gyro_x,gyro_y,gyro_z,rpm,vibe_x,clip_0,volt,curr,sv,sp,sh,sm,fs,mot_1,mot_2,mot_3,mot_4,hdop,nsats,fix_type,rc_rssi,rc_failsafe",
            csv_u11_rows,
        )
        u11_res = run_json(["analyze", "--log", str(u11_path), "--cells-s", "6", "--chemistry", "lipo", "--fft-size", "256", "--json"], "FL11_ulg_nom")
        u11_csv = run_json(["analyze", "--csv", str(u11_csv_path), "--cells-s", "6", "--chemistry", "lipo", "--fft-size", "256", "--json"], "FL11_csv_nom")
        assert u11_res["input_summary"]["mode"] == "px4_ulog"
        assert u11_res["verdict"] == "PASS" and u11_res["flight_ready"] is True, u11_res
        for k, st in u11_res["subsystem_summary"].items():
            assert st == "PASS", (k, st, u11_res["diagnostics"])
        assert abs(u11_res["subsystems"]["vibe"]["max_axis_p95_ms2"] - 5.4) < 1e-4
        assert abs(u11_res["subsystems"]["battery"]["pack_ir_ohm"] - 0.040) < 5e-4, u11_res["subsystems"]["battery"]
        assert abs(u11_res["subsystems"]["battery"]["pack_ir_ohm"] - u11_csv["subsystems"]["battery"]["pack_ir_ohm"]) < 5e-4
        assert u11_res["subsystems"]["motors"]["scale_detected"] == "pwm"
        assert len(u11_res["subsystems"]["motors"]["per_motor"]) == 4

        # FL11(b): actuator_motors fallback with persistent NaN in inactive slots 4..11
        u11b_chunks = [ulog_hdr(1, 0), ulog_b(), ulog_f("actuator_motors", "uint64_t timestamp;float[12] control;"), ulog_a(0, 1, "actuator_motors")]
        for i in range(10):
            ts_us = i * 50_000
            ctrls = [0.45, 0.46, 0.44, 0.45] + [nan_f] * 8
            u11b_chunks.append(ulog_d(1, struct.pack("<Q12f", ts_us, *ctrls)))
        u11b_path = td / "fl11_act_motors.ulg"
        u11b_path.write_bytes(b"".join(u11b_chunks))
        u11b_res = run_json(["analyze", "--log", str(u11b_path), "--json"], "FL11b_act_motors")
        assert u11b_res["subsystems"]["motors"]["status"] == "PASS"
        assert len(u11b_res["subsystems"]["motors"]["per_motor"]) == 4

        # FL11(c): ULog FFT 1x=90 Hz, 2x=180 Hz, 8x=720 Hz @ 2000 Hz + esc_status 5400 RPM
        n_uh = 2048
        fs_uh = 2000.0
        nz_uh = lcg_noise(n_uh, 0.015, seed=99)
        uh_chunks = [ulog_hdr(1, 0), ulog_b(), ulg_common_defs[0], ulg_common_defs[1], ulg_common_defs[2], ulog_a(0, 1, "sensor_gyro"), ulog_a(0, 2, "esc_status")]
        for i in range(n_uh):
            t = i / fs_uh
            ts_us = int(round(t * 1e6))
            sig = (
                0.35 * math.sin(2.0 * math.pi * 90.0 * t)
                + 0.22 * math.sin(2.0 * math.pi * 180.0 * t)
                + 0.14 * math.sin(2.0 * math.pi * 720.0 * t)
                + nz_uh[i]
            )
            uh_chunks.append(ulog_d(1, struct.pack("<Qfff", ts_us, sig, 0.0, 0.0)))
            if i % 64 == 0:
                ep = struct.pack("<QB16s", ts_us, 4, label16) + b"".join(struct.pack("<Qff", ts_us, 5400.0, 24.0) for _ in range(4)) + b"\x00" * 4
                uh_chunks.append(ulog_d(2, ep))
        uh_path = td / "fl11_harm.ulg"
        uh_path.write_bytes(b"".join(uh_chunks))
        uh_res = run_json(["fft", "--log", str(uh_path), "--fft-size", "1024", "--json"], "FL11c_harm")
        assert abs(uh_res["fft"]["dominant_peaks"][0]["freq_hz"] - 90.0) < 0.5
        assert uh_res["fft"]["interactional_harmonics_detected"] == ["2x", "8x"], uh_res["fft"]
        assert uh_res["fft"]["notch_recommendations"]["ardupilot"]["INS_HNTCH_MODE"] == 3
        assert abs(uh_res["fft"]["notch_recommendations"]["ardupilot"]["INS_HNTCH_REF"] - 1.0) < 1e-6

        # FL12: ArduPilot DataFlash (.bin) full numerical equivalence vs CSV (all 19 format chars + idempotent FMT 0x80)
        df_chunks = [
            # Self-defining FMT 0x80 (idempotent re-registration)
            df_fmt(0x80, 89, "FMT", "BBnNZ", "Type,Length,Name,Format,Columns"),
            # Non-target messages exercising all 19 format chars (split to respect DataFlash 16-byte Format field)
            df_fmt(1, 3 + 126, "TST1", "bBhHiIqQfdnNZ", "a,b,c,d,e,f,g,h,i,j,k,l,m"),
            df_fmt(11, 3 + 17, "TST2", "cCeELM", "n,o,p,q,r,s"),
            df_fmt(2, 3 + 8 + 1 + 24, "IMU", "QBffffff", "TimeUS,I,GyrX,GyrY,GyrZ,AccX,AccY,AccZ"),
            df_fmt(3, 3 + 8 + 1 + 12 + 12, "VIBE", "QBfffIII", "TimeUS,IMU,VibeX,VibeY,VibeZ,Clip0,Clip1,Clip2"),
            df_fmt(4, 3 + 8 + 1 + 12, "BAT", "QBfff", "TimeUS,Inst,Volt,Curr,VoltR"),
            df_fmt(5, 3 + 8 + 1 + 8 + 2, "XKF4", "QBccccH", "TimeUS,C,SV,SP,SH,SM,FS"),
            df_fmt(6, 3 + 8 + 16, "RCOU", "QHHHHHHHH", "TimeUS,C1,C2,C3,C4,C5,C6,C7,C8"),
            df_fmt(7, 3 + 8 + 1 + 1 + 1 + 2 + 8, "GPS", "QBBBCLL", "TimeUS,I,Status,NSats,HDop,Lat,Lng"),
            df_fmt(8, 3 + 8 + 1, "RCIN", "QB", "TimeUS,RSSI"),
            df_fmt(9, 3 + 8 + 1 + 4, "ESC", "QBi", "TimeUS,Instance,RPM"),
            df_fmt(10, 3 + 8 + 4, "CTUN", "Qf", "TimeUS,ThO"),
        ]
        # Skipped TST1/TST2 records exercising all 19 DataFlash format chars
        df_chunks.append(df_msg(1, struct.pack("<bBhHiIqQfd4s16s64s", -1, 2, -3, 4, -5, 6, -7, 8, 1.5, 2.5, b"TEST", b"HELLO", b"WORLD")))
        df_chunks.append(df_msg(11, struct.pack("<hHiIiB", -123, 456, -789, 1011, -235000000, 5)))
        n_df = 1024
        fs_df = 1000.0
        nz_df = lcg_noise(n_df, 0.03, seed=77)
        csv_df_rows: list[str] = []
        for i in range(n_df):
            t = i / fs_df
            ts_us = int(round(t * 1e6))
            gx = 0.45 * math.sin(2.0 * math.pi * 120.0 * t) + nz_df[i]
            df_chunks.append(df_msg(2, struct.pack("<QBffffff", ts_us, 0, gx, 0.0, 0.0, 0.0, 0.0, -9.80665)))
            if i % 32 == 0:
                df_chunks.append(df_msg(3, struct.pack("<QBfffIII", ts_us, 0, 5.5, 5.1, 5.8, 0, 0, 0)))
                curr = 10.0 + 12.0 * (1.0 if ((i // 128) % 2 == 1) else 0.0)
                volt = 24.5 - 0.040 * curr
                df_chunks.append(df_msg(4, struct.pack("<QBfff", ts_us, 0, volt, curr, volt)))
                df_chunks.append(df_msg(5, struct.pack("<QBhhhhH", ts_us, 0, 15, 12, 10, 8, 0)))
                df_chunks.append(df_msg(6, struct.pack("<QHHHHHHHH", ts_us, 1420, 1425, 1418, 1422, 0, 0, 0, 0)))
                df_chunks.append(df_msg(7, struct.pack("<QBBBHii", ts_us, 0, 3, 14, 95, -235000000, -466000000)))
                df_chunks.append(df_msg(8, struct.pack("<QB", ts_us, 92)))
                # 4 ESC instances at IDENTICAL TimeUS -> average must be (7100+7200+7200+7300)/4 = 7200 RPM (120 Hz)
                for e_inst, e_rpm in ((0, 7100), (1, 7200), (2, 7200), (3, 7300)):
                    df_chunks.append(df_msg(9, struct.pack("<QBi", ts_us, e_inst, e_rpm)))
                df_chunks.append(df_msg(10, struct.pack("<Qf", ts_us, 0.42)))
            else:
                curr = 10.0 + 12.0 * (1.0 if ((i // 128) % 2 == 1) else 0.0)
                volt = 24.5 - 0.040 * curr
            csv_df_rows.append(
                f"{t:.6f},{gx:.6f},0.0,0.0,7200,5.5,5.1,5.8,0,{volt:.4f},{curr:.2f},0.15,0.12,0.10,0.08,0,1420,1425,1418,1422,0.95,14,3,92,0"
            )
        df_path = td / "fl12_flight.bin"
        df_path.write_bytes(b"".join(df_chunks))
        df_csv_path = write_csv(
            td / "fl12_flight.csv",
            "time_s,gyro_x,gyro_y,gyro_z,rpm,vibe_x,vibe_y,vibe_z,clip_0,volt,curr,sv,sp,sh,sm,fs,mot_1,mot_2,mot_3,mot_4,hdop,nsats,fix_type,rc_rssi,rc_failsafe",
            csv_df_rows,
        )
        df_res = run_json(["analyze", "--log", str(df_path), "--cells-s", "6", "--fft-size", "1024", "--json"], "FL12_df")
        df_csv_res = run_json(["analyze", "--csv", str(df_csv_path), "--cells-s", "6", "--fft-size", "1024", "--json"], "FL12_csv")
        assert df_res["input_summary"]["mode"] == "ardupilot_dataflash"
        assert df_res["input_summary"]["binary_meta"]["skipped_messages_count"] == 2
        assert abs(df_res["subsystems"]["fft"]["dominant_peaks"][0]["freq_hz"] - 120.0) < 0.5
        assert abs(df_res["subsystems"]["fft"]["fundamental_hz"]["value"] - 120.0) < 1e-3, df_res["subsystems"]["fft"]["fundamental_hz"]
        assert abs(df_res["subsystems"]["battery"]["pack_ir_ohm"] - 0.040) < 5e-4
        assert abs(df_res["subsystems"]["battery"]["pack_ir_ohm"] - df_csv_res["subsystems"]["battery"]["pack_ir_ohm"]) < 5e-4
        assert abs(df_res["subsystems"]["ekf"]["channels"]["vel_ratio"]["stats"]["max"] - 0.15) < 1e-5
        assert abs(df_res["subsystems"]["gnss"]["hdop_max"] - 0.95) < 1e-5
        assert len(df_res["subsystems"]["motors"]["per_motor"]) == 4  # C5..C8 == 0 filtered out
        assert df_res["subsystems"]["vibe"]["status"] == "PASS"
        assert df_res["subsystems"]["gnss"]["status"] == "PASS"
        assert df_res["subsystems"]["rc"]["status"] == "PASS"
        # Focused subcommands: battery --log (.ulg/.bin) and fft --log (.bin) parity vs CSV
        u11_bat = run_json(["battery", "--log", str(u11_path), "--cells-s", "6", "--json"], "FL11_bat_sub")
        assert abs(u11_bat["battery"]["pack_ir_ohm"] - u11_csv["subsystems"]["battery"]["pack_ir_ohm"]) < 5e-4
        df_bat = run_json(["battery", "--log", str(df_path), "--cells-s", "6", "--json"], "FL12_bat_sub")
        assert abs(df_bat["battery"]["pack_ir_ohm"] - df_csv_res["subsystems"]["battery"]["pack_ir_ohm"]) < 5e-4
        df_fft = run_json(["fft", "--log", str(df_path), "--fft-size", "1024", "--json"], "FL12_fft_sub")
        assert abs(df_fft["fft"]["dominant_peaks"][0]["freq_hz"] - df_csv_res["subsystems"]["fft"]["dominant_peaks"][0]["freq_hz"]) < 0.2

        # FL13: Anomalies (ULog reset-proof clipping parity vs CSV + DataFlash anomalies + legacy fallbacks)
        clips_u13 = [0, 0, 2, 2, 0, 1, 1, 1]
        u13_chunks = [ulog_hdr(1, 0), ulog_b(), ulg_common_defs[3], ulog_a(0, 1, "vehicle_imu_status")]
        u13_csv_rows: list[str] = []
        for i, cval in enumerate(clips_u13):
            t = i * 0.1
            u13_chunks.append(ulog_d(1, struct.pack("<QIIIf", int(round(t * 1e6)), cval, 0, 0, 6.0)))
            u13_csv_rows.append(f"{t:.2f},6.0,{cval}")
        u13_path = td / "fl13_clip.ulg"
        u13_path.write_bytes(b"".join(u13_chunks))
        u13_res = run_json(["analyze", "--log", str(u13_path), "--json"], "FL13_ulg_clip")
        u13_csv = run_json(["analyze", "--csv", str(write_csv(td / "fl13_clip.csv", "time_s,vibe_x,clip_0", u13_csv_rows)), "--json"], "FL13_csv_clip")
        assert u13_res["subsystems"]["vibe"]["status"] == "FAIL" and u13_res["flight_ready"] is False
        assert u13_res["subsystems"]["vibe"]["clip_delta_total"] == 3 == u13_csv["subsystems"]["vibe"]["clip_delta_total"]
        assert any(d["priority"] == "CRITICAL" and d["code"] == "VIBE_CLIP_DETECTED" for d in u13_res["diagnostics"])

        # DataFlash anomalies + legacy fallbacks (GYR, CURR, NKF4, VIBE.Clip, RSSI.RXRSSI, all-zero RCOU)
        d13_chunks = [
            df_fmt(2, 3 + 8 + 1 + 12, "GYR", "QBfff", "TimeUS,I,GyrX,GyrY,GyrZ"),
            df_fmt(3, 3 + 8 + 12 + 4, "VIBE", "QfffI", "TimeUS,VibeX,VibeY,VibeZ,Clip"),
            df_fmt(4, 3 + 8 + 8, "CURR", "Qff", "TimeUS,Volt,Curr"),
            df_fmt(5, 3 + 8 + 1 + 8 + 2, "NKF4", "QBccccH", "TimeUS,C,SV,SP,SH,SM,FS"),
            df_fmt(6, 3 + 8 + 16, "RCOU", "QHHHHHHHH", "TimeUS,C1,C2,C3,C4,C5,C6,C7,C8"),
            df_fmt(7, 3 + 8 + 1 + 1 + 1 + 2, "GPS", "QBBBC", "TimeUS,I,Status,NSats,HDop"),
            df_fmt(8, 3 + 8 + 4, "RSSI", "Qf", "TimeUS,RXRSSI"),
        ]
        for i in range(10):
            ts_us = i * 100_000
            d13_chunks.append(df_msg(2, struct.pack("<QBfff", ts_us, 0, 0.01, 0.0, 0.0)))
            d13_chunks.append(df_msg(3, struct.pack("<QfffI", ts_us, 7.0, 6.0, 7.5, 0 if i < 5 else 2)))
            d13_chunks.append(df_msg(4, struct.pack("<Qff", ts_us, 22.0, 10.0 + (i % 2) * 5.0)))
            d13_chunks.append(df_msg(5, struct.pack("<QBhhhhH", ts_us, 0, 130 if i == 4 else 10, 10, 10, 10, 1 if i == 4 else 0)))
            d13_chunks.append(df_msg(6, struct.pack("<QHHHHHHHH", ts_us, 0, 0, 0, 0, 0, 0, 0, 0)))  # all-zero RCOU -> NOT_PRESENT
            d13_chunks.append(df_msg(7, struct.pack("<QBBBH", ts_us, 0, 2, 5, 420)))
            d13_chunks.append(df_msg(8, struct.pack("<Qf", ts_us, 0.15)))  # 0.15 -> 15% FAIL
        d13_path = td / "fl13_legacy.bin"
        d13_path.write_bytes(b"".join(d13_chunks))
        d13_res = run_json(["analyze", "--log", str(d13_path), "--json"], "FL13_df_legacy")
        assert d13_res["subsystems"]["vibe"]["status"] == "FAIL"
        assert d13_res["subsystems"]["ekf"]["status"] == "FAIL"
        assert d13_res["subsystems"]["motors"]["status"] == "NOT_PRESENT"
        assert d13_res["subsystems"]["gnss"]["status"] == "FAIL"
        assert d13_res["subsystems"]["rc"]["status"] == "FAIL" and abs(d13_res["subsystems"]["rc"]["rssi_min"] - 15.0) < 1e-3

        # FL14: Multi-instance selection (ULog multi_id & DataFlash I/Inst)
        n_m = 512
        fs_m = 500.0
        u14_chunks = [ulog_hdr(1, 0), ulog_b(), ulg_common_defs[2], ulg_common_defs[4], ulog_a(0, 1, "sensor_gyro"), ulog_a(1, 2, "sensor_gyro"), ulog_a(0, 3, "battery_status"), ulog_a(1, 4, "battery_status")]
        for i in range(n_m):
            t = i / fs_m
            ts_us = int(round(t * 1e6))
            u14_chunks.append(ulog_d(1, struct.pack("<Qfff", ts_us, 0.4 * math.sin(2.0 * math.pi * 80.0 * t), 0.0, 0.0)))
            u14_chunks.append(ulog_d(2, struct.pack("<Qfff", ts_us, 0.4 * math.sin(2.0 * math.pi * 140.0 * t), 0.0, 0.0)))
            if i % 16 == 0:
                curr = 10.0 + 10.0 * (1.0 if ((i // 32) % 2 == 1) else 0.0)
                u14_chunks.append(ulog_d(3, struct.pack("<Qff", ts_us, 24.5 - 0.030 * curr, curr)))
                u14_chunks.append(ulog_d(4, struct.pack("<Qff", ts_us, 24.5 - 0.080 * curr, curr)))
        u14_path = td / "fl14_multi.ulg"
        u14_path.write_bytes(b"".join(u14_chunks))
        u14_def = run_json(["analyze", "--log", str(u14_path), "--fft-size", "256", "--json"], "FL14_ulg_def")
        assert abs(u14_def["subsystems"]["fft"]["dominant_peaks"][0]["freq_hz"] - 80.0) < 0.8
        assert abs(u14_def["subsystems"]["battery"]["pack_ir_ohm"] - 0.030) < 5e-4
        assert u14_def["input_summary"]["instances_available"]["imu"] == [0, 1]
        u14_i1 = run_json(["analyze", "--log", str(u14_path), "--imu-instance", "1", "--bat-instance", "1", "--fft-size", "256", "--json"], "FL14_ulg_i1")
        assert abs(u14_i1["subsystems"]["fft"]["dominant_peaks"][0]["freq_hz"] - 140.0) < 0.8
        assert abs(u14_i1["subsystems"]["battery"]["pack_ir_ohm"] - 0.080) < 5e-4
        assert u14_i1["input_summary"]["instances_selected"]["imu"] == 1
        assert u14_i1["input_summary"]["instances_selected"]["battery"] == 1
        assert_bad_bin(["analyze", "--log", str(u14_path), "--imu-instance", "9"], "not found")

        # DataFlash multi-instance (with legacy no-instance VIBE confirming --imu-instance 1 does not fail)
        d14_chunks = [
            df_fmt(2, 3 + 8 + 1 + 12, "IMU", "QBfff", "TimeUS,I,GyrX,GyrY,GyrZ"),
            df_fmt(3, 3 + 8 + 12, "VIBE", "Qfff", "TimeUS,VibeX,VibeY,VibeZ"),
            df_fmt(4, 3 + 8 + 1 + 8, "BAT", "QBff", "TimeUS,Inst,Volt,Curr"),
        ]
        for i in range(n_m):
            t = i / fs_m
            ts_us = int(round(t * 1e6))
            d14_chunks.append(df_msg(2, struct.pack("<QBfff", ts_us, 0, 0.4 * math.sin(2.0 * math.pi * 80.0 * t), 0.0, 0.0)))
            d14_chunks.append(df_msg(2, struct.pack("<QBfff", ts_us, 1, 0.4 * math.sin(2.0 * math.pi * 140.0 * t), 0.0, 0.0)))
            if i % 16 == 0:
                curr = 10.0 + 10.0 * (1.0 if ((i // 32) % 2 == 1) else 0.0)
                d14_chunks.append(df_msg(3, struct.pack("<Qfff", ts_us, 5.0, 5.0, 5.0)))
                d14_chunks.append(df_msg(4, struct.pack("<QBff", ts_us, 0, 24.5 - 0.030 * curr, curr)))
                d14_chunks.append(df_msg(4, struct.pack("<QBff", ts_us, 1, 24.5 - 0.080 * curr, curr)))
        d14_path = td / "fl14_multi.bin"
        d14_path.write_bytes(b"".join(d14_chunks))
        d14_i1 = run_json(["analyze", "--log", str(d14_path), "--imu-instance", "1", "--bat-instance", "1", "--fft-size", "256", "--json"], "FL14_df_i1")
        assert abs(d14_i1["subsystems"]["fft"]["dominant_peaks"][0]["freq_hz"] - 140.0) < 0.8
        assert abs(d14_i1["subsystems"]["battery"]["pack_ir_ohm"] - 0.080) < 5e-4

        # FL15: Partial logs, --log auto-detect (CSV + binary stdin '-'), windowing, human text output
        u15_part = td / "fl15_bat.ulg"
        u15_part_chunks = [ulog_hdr(1, 0), ulog_b(), ulg_common_defs[4], ulog_a(0, 1, "battery_status")]
        for i in range(12):
            curr = 10.0 + (10.0 if i % 2 else 0.0)
            u15_part_chunks.append(ulog_d(1, struct.pack("<Qff", i * 100_000, 24.5 - 0.040 * curr, curr)))
        u15_part.write_bytes(b"".join(u15_part_chunks))
        u15_res = run_json(["analyze", "--log", str(u15_part), "--json"], "FL15_ulg_part")
        assert u15_res["subsystems"]["battery"]["status"] == "PASS"
        assert u15_res["subsystems"]["fft"]["status"] == "NOT_PRESENT"
        assert u15_res["subsystems"]["vibe"]["status"] == "NOT_PRESENT"

        d15_part = td / "fl15_vibe.bin"
        d15_part_bytes = b"".join([df_fmt(3, 3 + 8 + 12, "VIBE", "Qfff", "TimeUS,VibeX,VibeY,VibeZ")] + [df_msg(3, struct.pack("<Qfff", i * 100_000, 6.0, 6.0, 6.0)) for i in range(10)])
        d15_part.write_bytes(d15_part_bytes)
        d15_res = run_json(["analyze", "--log", str(d15_part), "--json"], "FL15_df_part")
        assert d15_res["subsystems"]["vibe"]["status"] == "PASS"
        assert d15_res["subsystems"]["battery"]["status"] == "NOT_PRESENT"

        # --log auto-detect CSV & binary stdin '-'
        csv_via_log = run_json(["analyze", "--log", str(fl1_csv), "--cells-s", "6", "--fft-size", "512", "--json"], "FL15_csv_via_log")
        assert csv_via_log["input_summary"]["mode"] == "single_csv"
        sp_u = run_bytes(["analyze", "--log", "-", "--cells-s", "6", "--fft-size", "256", "--json"], u11_path.read_bytes())
        assert sp_u.returncode == 0, sp_u.stderr
        assert parse_strict(sp_u.stdout.decode("utf-8"), "FL15_stdin_ulg")["verdict"] == "PASS"
        sp_d = run_bytes(["analyze", "--log", "-", "--cells-s", "6", "--fft-size", "1024", "--json"], df_path.read_bytes())
        assert sp_d.returncode == 0, sp_d.stderr
        assert parse_strict(sp_d.stdout.decode("utf-8"), "FL15_stdin_df")["input_summary"]["mode"] == "ardupilot_dataflash"

        # Time windowing on .ulg and .bin (proves len(col) == len(time_s) with interpolated rpm/throttle)
        uw = run_json(["analyze", "--log", str(u11_path), "--t-start", "0.2", "--t-end", "0.8", "--json"], "FL15_ulg_win")
        assert uw["input_summary"]["duration_s"] <= 0.61
        dw = run_json(["analyze", "--log", str(df_path), "--t-start", "0.2", "--t-end", "0.8", "--json"], "FL15_df_win")
        assert dw["input_summary"]["duration_s"] <= 0.61

        for sub_args in (
            ["analyze", "--log", str(u11_path), "--cells-s", "6", "--fft-size", "256"],
            ["fft", "--log", str(uh_path), "--fft-size", "1024"],
            ["battery", "--log", str(df_path), "--cells-s", "6"],
        ):
            tp = run_cmd([*py, la_script, *sub_args])
            assert tp.returncode == 0, (sub_args, tp.stderr)
            assert "None" not in tp.stdout
            assert not neg_zero_re.search(tp.stdout), sub_args
            assert not re.search(r"\b(?:nan|inf|infinity)\b", tp.stdout, flags=re.IGNORECASE), sub_args

        # FL16: Binary fail-closed rejection matrix
        def wb(name: str, data: bytes) -> str:
            p = td / name
            p.write_bytes(data)
            return str(p)

        # ULog bad cases
        u_app_bad = ulog_hdr(1, 0) + ulog_b(incompat=bytes([0x01, 0, 0, 0, 0, 0, 0, 0]), offsets=(999999, 0, 0))
        u_mid_nan = b"".join([
            ulog_hdr(1, 0), ulog_b(), ulg_common_defs[7], ulog_a(0, 1, "actuator_motors"),
            ulog_d(1, struct.pack("<Q12f", 0, 0.5, 0.5, 0.5, 0.5, *([nan_f] * 8))),
            ulog_d(1, struct.pack("<Q12f", 100_000, 0.5, nan_f, 0.5, 0.5, *([nan_f] * 8))),
        ])
        u_ao_var_nan = b"".join([
            ulog_hdr(1, 0), ulog_b(), ulg_common_defs[6], ulog_a(0, 1, "actuator_outputs"),
            ulog_d(1, struct.pack("<QI16f", 0, 4, 1400.0, 1400.0, 1400.0, 1400.0, *([nan_f] * 12))),
            ulog_d(1, struct.pack("<QI16f", 100_000, 2, 1400.0, 1400.0, nan_f, 1400.0, *([nan_f] * 12))),
        ])
        bad_bin_cases: list[tuple[list[str], str, bytes | None]] = [
            # ULog header / framing / flag bits
            (["analyze", "--log", wb("b_magic.ulg", b"NOTULOG1234567890")], "magic", None),
            (["analyze", "--log", wb("b_ver0.ulg", ulog_hdr(0, 0))], "version", None),
            (["analyze", "--log", wb("b_ver2.ulg", ulog_hdr(2, 0))], "version", None),
            (["analyze", "--log", wb("b_shorthdr.ulg", b"ULog\x01\x12\x35\x01")], "Truncated", None),
            (["analyze", "--log", wb("b_trunchdr.ulg", ulog_hdr(1, 0) + b"\x04")], "Truncated", None),
            (["analyze", "--log", wb("b_truncpay.ulg", ulog_hdr(1, 0) + struct.pack("<HB", 20, ord("B")) + b"\x00" * 5)], "Truncated", None),
            (["analyze", "--log", wb("b_bsize.ulg", ulog_hdr(1, 0) + ulog_msg("B", b"\x00" * 39))], "40", None),
            (["analyze", "--log", wb("b_inc02.ulg", ulog_hdr(1, 0) + ulog_b(incompat=bytes([0x02, 0, 0, 0, 0, 0, 0, 0])))], "incompat_flags", None),
            (["analyze", "--log", wb("b_incb1.ulg", ulog_hdr(1, 0) + ulog_b(incompat=bytes([0, 0x01, 0, 0, 0, 0, 0, 0])))], "incompat_flags", None),
            (["analyze", "--log", wb("b_appbad.ulg", u_app_bad)], "DATA_APPENDED", None),
            (["analyze", "--log", "-"], "DATA_APPENDED", u_app_bad),
            # ULog format 'F' / subscription 'A' / data 'D'
            (["analyze", "--log", wb("b_cycaa.ulg", ulog_hdr(1, 0) + ulog_f("self_t", "uint64_t timestamp;self_t next;"))], "Cyclic", None),
            (["analyze", "--log", wb("b_cycab.ulg", ulog_hdr(1, 0) + ulog_f("ta", "tb x;") + ulog_f("tb", "ta y;"))], "Cyclic", None),
            (["analyze", "--log", wb("b_emptyf.ulg", ulog_hdr(1, 0) + ulog_f("bad", "uint64_t timestamp;;float x;"))], "Empty field", None),
            (["analyze", "--log", wb("b_bomb.ulg", ulog_hdr(1, 0) + ulog_f("bomb", "uint64_t timestamp;float[99999] data;"))], "array length", None),
            (["analyze", "--log", wb("b_aundef.ulg", ulog_hdr(1, 0) + ulog_a(0, 1, "no_such_msg"))], "undefined format", None),
            (["analyze", "--log", wb("b_dunk.ulg", ulog_hdr(1, 0) + ulog_d(99, b"\x00" * 8))], "unknown", None),
            (["analyze", "--log", wb("b_dsize.ulg", ulog_hdr(1, 0) + ulg_common_defs[4] + ulog_a(0, 1, "battery_status") + ulog_d(1, b"\x00" * 10))], "size mismatch", None),
            # ULog NaN/Inf, mid-stream active NaN, monotonicity, duration, limits
            (["analyze", "--log", wb("b_unan.ulg", ulog_hdr(1, 0) + ulg_common_defs[4] + ulog_a(0, 1, "battery_status") + ulog_d(1, struct.pack("<Qff", 0, nan_f, 1.0)) + ulog_d(1, struct.pack("<Qff", 1000, 24.0, 1.0)))], "Non-finite", None),
            (["analyze", "--log", wb("b_uinf.ulg", ulog_hdr(1, 0) + ulg_common_defs[4] + ulog_a(0, 1, "battery_status") + ulog_d(1, struct.pack("<Qff", 0, float("inf"), 1.0)))], "Non-finite", None),
            (["analyze", "--log", wb("b_midnan.ulg", u_mid_nan)], "Mid-stream NaN", None),
            (["analyze", "--log", wb("b_aonan.ulg", u_ao_var_nan)], "Non-finite", None),
            (["analyze", "--log", wb("b_uregr.ulg", ulog_hdr(1, 0) + ulg_common_defs[4] + ulog_a(0, 1, "battery_status") + ulog_d(1, struct.pack("<Qff", 200_000, 24.0, 1.0)) + ulog_d(1, struct.pack("<Qff", 100_000, 24.0, 1.0)))], "Regressive", None),
            (["analyze", "--log", wb("b_uzero.ulg", ulog_hdr(1, 0) + ulg_common_defs[4] + ulog_a(0, 1, "battery_status") + ulog_d(1, struct.pack("<Qff", 1000, 24.0, 1.0)) + ulog_d(1, struct.pack("<Qff", 1000, 24.0, 1.0)))], "Zero-duration", None),
            (["analyze", "--log", str(u11_path), "--max-file-mb", "0.001"], "max-file-mb", None),
            (["analyze", "--log", str(u11_path), "--max-rows", "5"], "max-rows", None),
            # DataFlash bad cases
            (["analyze", "--log", wb("b_dfmagic.bin", b"\x00\x01\x02\x03")], "magic", None),
            (["analyze", "--log", wb("b_dffmttr.bin", b"\xa3\x95\x80" + b"\x00" * 10)], "Truncated", None),
            (["analyze", "--log", wb("b_dflen0.bin", df_fmt(10, 0, "BAD", "", ""))], "Length", None),
            (["analyze", "--log", wb("b_dflen2.bin", df_fmt(10, 2, "BAD", "", ""))], "Length", None),
            (["analyze", "--log", wb("b_dflenmm.bin", df_fmt(10, 20, "BAD", "Q", "TimeUS"))], "mismatch", None),
            (["analyze", "--log", wb("b_dfchar.bin", df_fmt(1, 15, "IMU", "Q?", "TimeUS,X"))], "Unknown DataFlash format char", None),
            (["analyze", "--log", wb("b_dfcolmm.bin", df_fmt(10, 15, "BAD", "Qf", "TimeUS"))], "column count mismatch", None),
            (["analyze", "--log", wb("b_dffmtconf.bin", df_fmt(4, 19, "BAT", "Qff", "TimeUS,Volt,Curr") + df_fmt(4, 15, "BAT", "Qf", "TimeUS,Volt"))], "Conflicting", None),
            (["analyze", "--log", wb("b_dfundef.bin", df_msg(77, b"\x00" * 8))], "Undefined DataFlash", None),
            (["analyze", "--log", wb("b_dfsync.bin", df_fmt(4, 19, "BAT", "Qff", "TimeUS,Volt,Curr") + b"\xde\xad\xbe")], "sync lost", None),
            (["analyze", "--log", wb("b_dftrunc.bin", df_fmt(4, 19, "BAT", "Qff", "TimeUS,Volt,Curr") + df_msg(4, b"\x00" * 5))], "Truncated", None),
            (["analyze", "--log", wb("b_dfnan.bin", df_fmt(4, 19, "BAT", "Qff", "TimeUS,Volt,Curr") + df_msg(4, struct.pack("<Qff", 0, nan_f, 1.0)) + df_msg(4, struct.pack("<Qff", 1000, 24.0, 1.0)))], "Non-finite", None),
            (["analyze", "--log", wb("b_dfinf.bin", df_fmt(4, 19, "BAT", "Qff", "TimeUS,Volt,Curr") + df_msg(4, struct.pack("<Qff", 0, float("inf"), 1.0)))], "Non-finite", None),
            (["analyze", "--log", wb("b_dfregr.bin", df_fmt(4, 19, "BAT", "Qff", "TimeUS,Volt,Curr") + df_msg(4, struct.pack("<Qff", 5000, 24.0, 1.0)) + df_msg(4, struct.pack("<Qff", 1000, 24.0, 1.0)))], "Regressive", None),
            (["analyze", "--log", wb("b_dfzero.bin", df_fmt(4, 19, "BAT", "Qff", "TimeUS,Volt,Curr") + df_msg(4, struct.pack("<Qff", 1000, 24.0, 1.0)) + df_msg(4, struct.pack("<Qff", 1000, 24.0, 1.0)))], "Zero-duration", None),
            (["analyze", "--log", str(df_path), "--max-file-mb", "0.001"], "max-file-mb", None),
            (["analyze", "--log", str(df_path), "--max-rows", "5"], "max-rows", None),
            # CLI conflicts
            (["analyze", "--log", str(u11_path), "--csv", str(fl1_csv)], "mutually exclusive", None),
            (["analyze", "--log", str(u11_path), "--csv-dir", str(mdir)], "mutually exclusive", None),
            (["analyze", "--log", str(u11_path), "--imu-csv", str(fl1_csv)], "mutually exclusive", None),
            (["analyze", "--log", str(u11_path), "--imu-instance", "-1"], ">= 0", None),
        ]
        for bargs, hint, sbytes in bad_bin_cases:
            assert_bad_bin(bargs, hint, stdin_bytes=sbytes)

        # Pre-v2.0.0 hardening regressions (help %, BOM+quoted CSV, DF non-target skip, --allow-truncated-eof, cell_r_ohm)
        for hcmd in ("analyze", "fft", "battery"):
            hp = run_cmd([*py, la_script, hcmd, "--help"])
            assert hp.returncode == 0 and "Traceback" not in hp.stderr, (hcmd, hp.returncode, hp.stderr)

        bom_csv_bytes = (
            b'\xef\xbb\xbf" time_s ";" gyro_x ";" gyro_y ";" gyro_z ";" extra "\r\n'
            + b"".join(f'{i * 0.005:.4f};0.1;-0.1;0.05;"a;b"\r\n'.encode() for i in range(80))
            + b"\r\n\r\n"
        )
        bom_csv_path = td / "bom_quoted.csv"
        bom_csv_path.write_bytes(bom_csv_bytes)
        bom_res = run_cmd([*py, la_script, "analyze", "--log", str(bom_csv_path), "--delimiter", ";", "--json"])
        assert bom_res.returncode == 0, bom_res.stderr
        bom_dir = td / "bom_dir"
        bom_dir.mkdir(exist_ok=True)
        (bom_dir / "imu.csv").write_bytes(bom_csv_bytes)
        bom_dir_res = run_cmd([*py, la_script, "analyze", "--csv-dir", str(bom_dir), "--delimiter", ";", "--json"])
        assert bom_dir_res.returncode == 0, bom_dir_res.stderr

        # Decimal comma hint (no auto-conversion)
        dc_csv = td / "dec_comma.csv"
        dc_csv.write_text("time_s;gyro_x;gyro_y;gyro_z\n0,0;0,1;0,0;0,0\n0,1;0,1;0,0;0,0\n", encoding="utf-8")
        dc_res = run_cmd([*py, la_script, "analyze", "--log", str(dc_csv), "--delimiter", ";", "--json"])
        assert dc_res.returncode == 2 and "decimal comma" in dc_res.stderr.lower(), dc_res.stderr

        # DataFlash non-target FMT with unknown char skipped via Length
        df_skip_bytes = (
            df_fmt(1, 36, "IMU", "QBffffff", "TimeUS,I,GyrX,GyrY,GyrZ,AccX,AccY,AccZ")
            + df_fmt(12, 15, "CUST", "Qg", "TimeUS,Val")
            + df_msg(1, struct.pack("<QBffffff", 0, 0, 0.0, 0.0, 0.0, 0.0, 0.0, -9.81))
            + df_msg(12, struct.pack("<QI", 1000, 42))
            + df_msg(1, struct.pack("<QBffffff", 10000, 0, 0.0, 0.0, 0.0, 0.0, 0.0, -9.81))
        )
        df_skip_p = wb("df_skip_unk.bin", df_skip_bytes)
        df_skip_res = run_cmd([*py, la_script, "analyze", "--log", df_skip_p, "--json"])
        assert df_skip_res.returncode == 0, df_skip_res.stderr
        assert "CUST" in json.loads(df_skip_res.stdout)["input_summary"]["binary_meta"]["skipped_unknown_fmt_types"]

        # --allow-truncated-eof: default fail-closed vs opt-in CAUTION, and FMT-only still rejected
        ulg_trunc_p = wb("trunc_ok.ulg", u11_path.read_bytes()[:-5])
        assert run_cmd([*py, la_script, "analyze", "--log", ulg_trunc_p, "--json"]).returncode == 2
        ut_res = run_cmd([*py, la_script, "analyze", "--log", ulg_trunc_p, "--allow-truncated-eof", "--json"])
        assert ut_res.returncode == 0, ut_res.stderr
        ut_d = json.loads(ut_res.stdout)
        assert ut_d["verdict"] in ("CAUTION", "FAIL")
        assert ut_d["input_summary"]["binary_meta"]["truncated_eof_salvaged"] is True
        assert any(d["code"] == "BINARY_TRUNCATED_EOF_SALVAGED" for d in ut_d["diagnostics"])

        df_trunc_p = wb("trunc_ok.bin", df_path.read_bytes()[:-5])
        assert run_cmd([*py, la_script, "analyze", "--log", df_trunc_p, "--json"]).returncode == 2
        dt_res = run_cmd([*py, la_script, "analyze", "--log", df_trunc_p, "--allow-truncated-eof", "--json"])
        assert dt_res.returncode == 0, dt_res.stderr
        assert json.loads(dt_res.stdout)["input_summary"]["binary_meta"]["truncated_eof_salvaged"] is True

        df_fmt_only_trunc = wb("fmt_only_trunc.bin", df_fmt(4, 19, "BAT", "Qff", "TimeUS,Volt,Curr") + b"\xa3\x95\x80\x01")
        assert run_cmd([*py, la_script, "analyze", "--log", df_fmt_only_trunc, "--allow-truncated-eof", "--json"]).returncode == 2

        # battery_opt_compat.cell_r_ohm matches cell_dcir_est_mohm / 1000 (unconditional assertion)
        bat_res_p = run_cmd([*py, la_script, "battery", "--log", str(u11_path), "--cells-s", "6", "--cells-p", "2", "--json"])
        assert bat_res_p.returncode == 0, bat_res_p.stderr
        compat = parse_strict_json(bat_res_p.stdout, "FL_compat")["battery"]["battery_opt_compat"]
        assert compat["cell_dcir_est_mohm"] is not None, compat
        assert compat["cell_r_ohm"] is not None, compat
        assert compat["dcir_mohm_25c"] == compat["cell_dcir_est_mohm"], compat
        assert compat["cells_s"] == 6 and compat["parallel_p"] == 2 and compat["model_mode"] == "dcir_fixed", compat
        assert abs(compat["cell_r_ohm"] - compat["cell_dcir_est_mohm"] / 1000.0) < 1e-6, compat

        # Wave 1 (P0-04): ULog format redefinition DoS must fail fast (< 1.0 s) with rc=2
        def _umsg(t: str, p: bytes) -> bytes:
            return struct.pack("<HB", len(p), ord(t)) + p
        dos_buf = bytearray(b"ULog\x01\x12\x35" + struct.pack("<BQ", 1, 0))
        for i in range(200):
            dos_buf += _umsg("F", f"f{i}:uint8_t[1000] a".encode())
        for _ in range(30):
            dos_buf += _umsg("F", b"f0:uint8_t[1000] a")
            dos_buf += _umsg("R", struct.pack("<H", 0))
        dos_p = wb("dos_redef.ulg", bytes(dos_buf))
        t0 = time.monotonic()
        dos_res = run_cmd([*py, la_script, "analyze", "--log", dos_p, "--json"])
        elapsed = time.monotonic() - t0
        assert dos_res.returncode == 2 and "Error:" in dos_res.stderr and "Traceback" not in dos_res.stderr, (
            dos_res.returncode, dos_res.stderr
        )
        assert elapsed < 1.0, f"ULog DoS test took too long: {elapsed:.2f}s"

        # Wave 1 (P0-10, P1-20): strict --config types & deeply nested JSON
        for bad_cfg_txt in (
            '{"blades": true}',
            '{"has_esc_telemetry": "false"}',
            '{"fft_size": 1024.9}',
            '{"delimiter": 5}',
            '{"a":' * 1500 + '1' + '}' * 1500,
        ):
            bc_p = wb("bad_w1_la.json", bad_cfg_txt.encode("utf-8"))
            bc_res = run_cmd([*py, la_script, "analyze", "--log", str(u11_path), "--config", bc_p, "--json"])
            assert bc_res.returncode == 2 and "Error:" in bc_res.stderr and "Traceback" not in bc_res.stderr, (
                bad_cfg_txt[:40], bc_res.returncode, bc_res.stderr
            )

        # ------------------------------------------------------------------
        # Wave 3a: Real-world log compatibility regressions (CSV, ULog, DataFlash)
        # ------------------------------------------------------------------

        # W3a / P0-02: PX4 ulog2csv multi-alias collision resolution (raw beats filtered, hdop beats eph, rc OR)
        bat_ma_csv = write_csv(
            td / "battery_status_0.csv",
            "timestamp,voltage_v,voltage_filtered_v,current_a,current_filtered_a",
            [
                f"{i * 100_000},{24.6 - 0.04 * (10.0 + (i % 2) * 10.0):.4f},23.0,{10.0 + (i % 2) * 10.0:.2f},5.0"
                for i in range(10)
            ],
        )
        bat_ma = run_json(["analyze", "--csv", str(bat_ma_csv), "--json"], "W3a_P0_02_bat")
        assert abs(bat_ma["subsystems"]["battery"]["pack_ir_ohm"] - 0.040) < 1e-3, bat_ma["subsystems"]["battery"]
        assert abs(bat_ma["subsystems"]["battery"]["i_mean_a"] - 15.0) < 1e-3, bat_ma["subsystems"]["battery"]

        gps_ma_csv = write_csv(
            td / "vehicle_gps_position_0.csv",
            "timestamp,hdop,eph,satellites_used,fix_type",
            ["0,1.0,4.5,12,3", "100000,1.0,4.5,12,3", "200000,1.0,4.5,12,3"],
        )
        gps_ma = run_json(["analyze", "--csv", str(gps_ma_csv), "--json"], "W3a_P0_02_gps")
        assert gps_ma["subsystems"]["gnss"]["status"] == "PASS", gps_ma["subsystems"]["gnss"]
        assert abs(gps_ma["subsystems"]["gnss"]["hdop_p95"] - 1.0) < 1e-6

        rc_ma_csv = write_csv(
            td / "input_rc_0.csv",
            "timestamp,rssi,rc_failsafe,rc_lost",
            [
                "0,90,0,1",
                "100000,90,1,0",
                "200000,90,0,0",
                "300000,90,0,0",
                "400000,90,0,0",
            ],
        )
        rc_ma = run_json(["analyze", "--csv", str(rc_ma_csv), "--json"], "W3a_P0_02_rc")
        assert rc_ma["subsystems"]["rc"]["status"] == "FAIL"
        assert rc_ma["subsystems"]["rc"]["failsafe_count"] == 2, rc_ma["subsystems"]["rc"]

        # W3a / P0-03: DataFlash duplicate FMT Name with conflicting signatures
        df_dup_name = (
            df_fmt(130, 15, "IMU", "Qf", "TimeUS,GyrX")
            + df_fmt(131, 19, "IMU", "Qff", "TimeUS,GyrX,GyrY")
            + b"".join(df_msg(130, struct.pack("<Qf", i * 2500, 0.01)) for i in range(70))
            + b"".join(df_msg(131, struct.pack("<Qff", i * 2500, 0.01, 0.02)) for i in range(70, 80))
        )
        assert_bad_bin(["analyze", "--log", wb("w3a_df_dupname.bin", df_dup_name)], "Conflicting")

        # W3a / P1-08: Legitimate NaN sentinels in PX4 ULog & ArduPilot DataFlash (fail-closed Inf preserved)
        inf_f = float("inf")
        u_inn_def = ulog_f("estimator_innovation_test_ratios", "uint64_t timestamp;float gps_hvel;float gps_hpos;float baro_vpos;float ev_vpos;float mag_field;")
        u_thr_def = ulog_f("vehicle_thrust_setpoint", "uint64_t timestamp;float[3] xyz;")
        u_nan_ok_chunks = [
            ulog_hdr(1, 0), ulog_b(),
            ulg_common_defs[2], ulg_common_defs[4], ulg_common_defs[7], u_inn_def, u_thr_def,
            ulog_a(0, 1, "sensor_gyro"),
            ulog_a(0, 2, "battery_status"),
            ulog_a(0, 3, "estimator_innovation_test_ratios"),
            ulog_a(0, 4, "vehicle_thrust_setpoint"),
            ulog_a(0, 5, "actuator_motors"),
        ]
        for i in range(20):
            ts_us = i * 50_000
            u_nan_ok_chunks.append(ulog_d(1, struct.pack("<Qfff", ts_us, 0.01, 0.0, 0.0)))
            u_nan_ok_chunks.append(ulog_d(2, struct.pack("<Qff", ts_us, 24.0, nan_f)))
            hvel = nan_f if i < 2 else 0.12
            u_nan_ok_chunks.append(ulog_d(3, struct.pack("<Qfffff", ts_us, hvel, 0.10, 0.15, nan_f, 0.08)))
            tz = nan_f if i < 2 else -0.45
            u_nan_ok_chunks.append(ulog_d(4, struct.pack("<Qfff", ts_us, 0.0, 0.0, tz)))
            if i < 3:
                u_nan_ok_chunks.append(ulog_d(5, struct.pack("<Q12f", ts_us, *([nan_f] * 12))))
            else:
                u_nan_ok_chunks.append(ulog_d(5, struct.pack("<Q12f", ts_us, 0.45, 0.46, 0.44, 0.45, *([nan_f] * 8))))
        u_nan_ok_p = wb("w3a_nan_ok.ulg", b"".join(u_nan_ok_chunks))
        u_nan_ok = run_json(["analyze", "--log", u_nan_ok_p, "--json"], "W3a_P1_08_ulg_nan")
        assert u_nan_ok["subsystems"]["ekf"]["status"] == "PASS", u_nan_ok["subsystems"]["ekf"]
        assert u_nan_ok["subsystems"]["battery"]["status"] == "PASS"
        assert u_nan_ok["subsystems"]["battery"]["i_mean_a"] is None
        assert u_nan_ok["subsystems"]["motors"]["status"] == "PASS"
        assert len(u_nan_ok["subsystems"]["motors"]["per_motor"]) == 4
        assert u_nan_ok["input_summary"]["binary_meta"]["nan_sentinels_skipped"], u_nan_ok["input_summary"]["binary_meta"]

        # Micro-adjustment #1a: estimator_status row with vel_test_ratio=NaN and filter_fault_flags=1 must NOT be dropped
        u_fault_keep_chunks = [ulog_hdr(1, 0), ulog_b(), ulg_common_defs[5], ulog_a(0, 1, "estimator_status")]
        for i in range(11):
            ts_us = i * 100_000
            vr = nan_f if i == 0 else 0.10
            ff = 1 if i == 0 else 0
            u_fault_keep_chunks.append(ulog_d(1, struct.pack("<QffffI", ts_us, vr, 0.10, 0.10, 0.10, ff)))
        u_fault_keep = run_json(["analyze", "--log", wb("w3a_fault_keep.ulg", b"".join(u_fault_keep_chunks)), "--json"], "W3a_P1_08_fault_keep")
        assert u_fault_keep["subsystems"]["ekf"]["status"] == "FAIL", u_fault_keep["subsystems"]["ekf"]
        assert u_fault_keep["subsystems"]["ekf"]["fault_flags_nonzero_count"] == 1

        # Micro-adjustment #1b: sparse current_filtered_a (80% NaN) must be dropped, preserving volt series
        u_sparse_curr_chunks = [ulog_hdr(1, 0), ulog_b(), ulg_common_defs[4], ulog_a(0, 1, "battery_status")]
        for i in range(10):
            curr = 12.0 if i >= 8 else nan_f
            u_sparse_curr_chunks.append(ulog_d(1, struct.pack("<Qff", i * 100_000, 24.0, curr)))
        u_sparse_curr = run_json(["analyze", "--log", wb("w3a_sparse_curr.ulg", b"".join(u_sparse_curr_chunks)), "--json"], "W3a_P1_08_sparse_curr")
        assert u_sparse_curr["subsystems"]["battery"]["status"] == "PASS"
        assert u_sparse_curr["subsystems"]["battery"]["i_mean_a"] is None

        # ArduPilot DataFlash BAT (BATT_MONITOR=3): Curr=NaN, VoltR=NaN allowed
        df_bat_nan = b"".join(
            [df_fmt(4, 3 + 8 + 1 + 12, "BAT", "QBfff", "TimeUS,Inst,Volt,Curr,VoltR")]
            + [df_msg(4, struct.pack("<QBfff", i * 100_000, 0, 24.2, nan_f, nan_f)) for i in range(10)]
        )
        df_bat_nan_res = run_json(["analyze", "--log", wb("w3a_df_bat_nan.bin", df_bat_nan), "--json"], "W3a_P1_08_df_bat_nan")
        assert df_bat_nan_res["subsystems"]["battery"]["status"] == "PASS"
        assert df_bat_nan_res["subsystems"]["battery"]["i_mean_a"] is None
        df_nan_meta = df_bat_nan_res["input_summary"]["binary_meta"]["nan_sentinels_skipped"]
        assert "BAT[0].curr" in df_nan_meta and "BAT[0].volt_r" in df_nan_meta, df_nan_meta

        # Inf / -Inf must still fail closed in all optional fields
        for fname, blob in (
            ("w3a_inf_df_curr.bin", df_fmt(4, 3 + 8 + 1 + 12, "BAT", "QBfff", "TimeUS,Inst,Volt,Curr,VoltR") + df_msg(4, struct.pack("<QBfff", 0, 0, 24.2, inf_f, 24.2)) + df_msg(4, struct.pack("<QBfff", 100_000, 0, 24.2, 1.0, 24.2))),
            ("w3a_inf_df_voltr.bin", df_fmt(4, 3 + 8 + 1 + 12, "BAT", "QBfff", "TimeUS,Inst,Volt,Curr,VoltR") + df_msg(4, struct.pack("<QBfff", 0, 0, 24.2, 1.0, -inf_f)) + df_msg(4, struct.pack("<QBfff", 100_000, 0, 24.2, 1.0, 24.2))),
            ("w3a_inf_u_curr.ulg", ulog_hdr(1, 0) + ulog_b() + ulg_common_defs[4] + ulog_a(0, 1, "battery_status") + ulog_d(1, struct.pack("<Qff", 0, 24.0, inf_f)) + ulog_d(1, struct.pack("<Qff", 100_000, 24.0, 1.0))),
            ("w3a_inf_u_inn.ulg", ulog_hdr(1, 0) + ulog_b() + u_inn_def + ulog_a(0, 1, "estimator_innovation_test_ratios") + ulog_d(1, struct.pack("<Qfffff", 0, 0.1, 0.1, 0.1, -inf_f, 0.1)) + ulog_d(1, struct.pack("<Qfffff", 100_000, 0.1, 0.1, 0.1, 0.1, 0.1))),
            ("w3a_inf_u_mot.ulg", ulog_hdr(1, 0) + ulog_b() + ulg_common_defs[7] + ulog_a(0, 1, "actuator_motors") + ulog_d(1, struct.pack("<Q12f", 0, inf_f, 0.4, 0.4, 0.4, *([nan_f] * 8))) + ulog_d(1, struct.pack("<Q12f", 100_000, 0.4, 0.4, 0.4, 0.4, *([nan_f] * 8)))),
        ):
            assert_bad_bin(["analyze", "--log", wb(fname, blob)], "Non-finite")

        # W3a / P1-09: input_rc.rssi == -1 invalid sentinel handling
        rssi_csv = write_csv(td / "w3a_rssi.csv", "time_s,rc_rssi", ["0.0,80", "0.1,5", "0.2,-1"])
        rssi_res = run_json(["analyze", "--csv", str(rssi_csv), "--json"], "W3a_P1_09_csv")
        assert rssi_res["subsystems"]["rc"]["status"] == "FAIL"
        assert rssi_res["subsystems"]["rc"]["rssi_mode"] == "pct"
        assert abs(rssi_res["subsystems"]["rc"]["rssi_min"] - 5.0) < 1e-6
        assert rssi_res["subsystems"]["rc"]["rssi_invalid_count"] == 1

        u_rssi_bytes = b"".join([
            ulog_hdr(1, 0), ulog_b(), ulg_common_defs[9], ulog_a(0, 1, "input_rc"),
            ulog_d(1, struct.pack("<QiBB", 0, 80, 0, 0)),
            ulog_d(1, struct.pack("<QiBB", 100_000, 5, 0, 0)),
            ulog_d(1, struct.pack("<QiBB", 200_000, -1, 0, 0)),
        ])
        u_rssi_res = run_json(["analyze", "--log", wb("w3a_rssi.ulg", u_rssi_bytes), "--json"], "W3a_P1_09_ulg")
        assert u_rssi_res["subsystems"]["rc"]["status"] == "FAIL"
        assert u_rssi_res["subsystems"]["rc"]["rssi_mode"] == "pct"
        assert abs(u_rssi_res["subsystems"]["rc"]["rssi_min"] - 5.0) < 1e-6
        assert u_rssi_res["subsystems"]["rc"]["rssi_invalid_count"] == 1

        rssi_all_inv = run_json(["analyze", "--csv", str(write_csv(td / "w3a_rssi_inv.csv", "time_s,rc_rssi", ["0.0,-1", "0.1,-1", "0.2,-1"])), "--json"], "W3a_P1_09_all_inv")
        assert rssi_all_inv["subsystems"]["rc"]["status"] == "NOT_PRESENT"
        assert rssi_all_inv["subsystems"]["rc"]["rssi_invalid_count"] == 3

        rssi_dbm = run_json(["analyze", "--csv", str(write_csv(td / "w3a_rssi_dbm.csv", "time_s,rc_rssi", ["0.0,-70", "0.1,-100", "0.2,-1"])), "--json"], "W3a_P1_09_dbm")
        assert rssi_dbm["subsystems"]["rc"]["status"] == "CAUTION"
        assert rssi_dbm["subsystems"]["rc"]["rssi_mode"] == "dbm"
        assert abs(rssi_dbm["subsystems"]["rc"]["rssi_min"] - (-100.0)) < 1e-6
        assert rssi_dbm["subsystems"]["rc"]["rssi_invalid_count"] == 1

        # W3a / P1-10: clip_0..2 without vibe_x/y/z (+ micro-adjustment #3 alert-derived status)
        clip_only_fail = run_json(["analyze", "--csv", str(write_csv(td / "w3a_clip_only.csv", "time_s,clip_0,volt", ["0.0,0,24.0", "1.0,50,23.9"])), "--json"], "W3a_P1_10_fail")
        assert clip_only_fail["subsystems"]["vibe"]["status"] == "FAIL"
        assert clip_only_fail["subsystems"]["vibe"]["source"] == "clip_counters_only"
        assert clip_only_fail["subsystems"]["vibe"]["clip_delta_total"] == 50
        assert clip_only_fail["verdict"] == "FAIL"
        assert any(d["code"] == "VIBE_CLIP_DETECTED" for d in clip_only_fail["diagnostics"])

        clip_only_nz = run_json(["analyze", "--csv", str(write_csv(td / "w3a_clip_nz.csv", "time_s,clip_0", ["0.0,5", "1.0,5"])), "--json"], "W3a_P1_10_nz")
        assert clip_only_nz["subsystems"]["vibe"]["status"] == "CAUTION", clip_only_nz["subsystems"]["vibe"]
        assert clip_only_nz["subsystems"]["vibe"]["source"] == "clip_counters_only"
        assert any(d["code"] == "VIBE_CLIP_INITIAL_NONZERO" for d in clip_only_nz["diagnostics"])

        clip_only_ok = run_json(["analyze", "--csv", str(write_csv(td / "w3a_clip_ok.csv", "time_s,clip_0", ["0.0,0", "1.0,0"])), "--json"], "W3a_P1_10_ok")
        assert clip_only_ok["subsystems"]["vibe"]["status"] == "PASS"
        assert clip_only_ok["subsystems"]["vibe"]["source"] == "clip_counters_only"

        clip_with_acc = run_json(
            ["analyze", "--csv", str(write_csv(td / "w3a_clip_acc.csv", "time_s,clip_0,acc_x,acc_y,acc_z", ["0.0,0,0,0,-9.81", "0.5,2,0,0,-9.81", "1.0,5,0,0,-9.81"])), "--json"],
            "W3a_P1_10_acc",
        )
        assert clip_with_acc["subsystems"]["vibe"]["status"] == "FAIL"
        assert clip_with_acc["subsystems"]["vibe"]["clip_delta_total"] >= 5

        u_clip_def = ulog_f("vehicle_imu_status", "uint64_t timestamp;uint32_t[3] accel_clipping;")
        u_clip_only_bytes = b"".join([
            ulog_hdr(1, 0), ulog_b(), u_clip_def, ulog_a(0, 1, "vehicle_imu_status"),
            ulog_d(1, struct.pack("<QIII", 0, 0, 0, 0)),
            ulog_d(1, struct.pack("<QIII", 500_000, 4, 0, 0)),
        ])
        u_clip_res = run_json(["analyze", "--log", wb("w3a_clip.ulg", u_clip_only_bytes), "--json"], "W3a_P1_10_ulg")
        assert u_clip_res["subsystems"]["vibe"]["status"] == "FAIL"
        assert u_clip_res["subsystems"]["vibe"]["clip_delta_total"] == 4

        # W3a / P1-11: FFT n_uniform < 64 guard & Nyquist bound on notch recommendations
        burst_rows = ["0.0,0.1,0.0,0.0"] + ["1.0,0.2,0.0,0.0" for _ in range(64)] + ["2.0,0.1,0.0,0.0"]
        burst_res = run_json(["fft", "--csv", str(write_csv(td / "w3a_burst.csv", "time_s,gyro_x,gyro_y,gyro_z", burst_rows)), "--json"], "W3a_P1_11_burst")
        assert burst_res["fft"]["status"] == "NOT_PRESENT", burst_res["fft"]
        assert burst_res["fft"]["reason"] == "insufficient_samples"

        low_fs_rows = [f"{i * 0.1:.3f},{0.05 * math.sin(2.0 * math.pi * 2.0 * i * 0.1):.5f},0.0,0.0" for i in range(80)]
        low_fs_res = run_json(["fft", "--csv", str(write_csv(td / "w3a_lowfs.csv", "time_s,gyro_x,gyro_y,gyro_z", low_fs_rows)), "--hover-rpm", "600", "--fft-size", "64", "--json"], "W3a_P1_11_lowfs")
        assert low_fs_res["fft"]["status"] == "FAIL"
        assert low_fs_res["fft"]["notch_recommendations"] is None, low_fs_res["fft"]
        low_fs_codes = {d["code"] for d in low_fs_res["diagnostics"]}
        assert "FFT_NOTCH_OMITTED_LOW_FS" in low_fs_codes and "FFT_ALIASING_RISK" in low_fs_codes, low_fs_codes

        mid_fs_rows = [f"{i * 0.02:.4f},{0.05 * math.sin(2.0 * math.pi * 15.0 * i * 0.02):.5f},0.0,0.0" for i in range(80)]
        mid_fs_res = run_json(["fft", "--csv", str(write_csv(td / "w3a_midfs.csv", "time_s,gyro_x,gyro_y,gyro_z", mid_fs_rows)), "--hover-rpm", "1410", "--fft-size", "64", "--json"], "W3a_P1_11_midfs")
        nr_mid = mid_fs_res["fft"]["notch_recommendations"]
        assert nr_mid is not None
        assert abs(nr_mid["ardupilot"]["INS_HNTCH_FREQ"] - 22.5) < 1e-6 and nr_mid["ardupilot"]["INS_HNTCH_FREQ"] < 25.0
        assert abs(nr_mid["px4"]["IMU_GYRO_NF0_FRQ"] - 22.5) < 1e-6 and nr_mid["px4"]["IMU_GYRO_NF0_FRQ"] < 25.0

        # W3a / P1-12: --csv-dir real PX4 ulog2csv filenames/columns + micro-adjustment #2 motor CSV parity
        u2c_dir = td / "ulog2csv_dir"
        u2c_dir.mkdir()
        write_csv(
            u2c_dir / "flight_sensor_combined_0.csv",
            "timestamp,gyro_rad[0],gyro_rad[1],gyro_rad[2],accelerometer_m_s2[0],accelerometer_m_s2[1],accelerometer_m_s2[2]",
            [f"{i * 5000},{0.02 * math.sin(2.0 * math.pi * 20.0 * i * 0.005):.5f},0,0,0,0,-9.81" for i in range(128)],
        )
        write_csv(
            u2c_dir / "flight_vehicle_imu_status_0.csv",
            "timestamp,accel_vibration_metric,accel_clipping[0],accel_clipping[1],accel_clipping[2]",
            [f"{i * 50_000},5.2,0,0,0" for i in range(13)],
        )
        write_csv(
            u2c_dir / "flight_battery_status_0.csv",
            "timestamp,voltage_v,voltage_filtered_v,current_a,current_filtered_a",
            [f"{i * 50_000},{24.6 - 0.04 * (10.0 + (i % 2) * 10.0):.4f},23.0,{10.0 + (i % 2) * 10.0:.2f},5.0" for i in range(13)],
        )
        write_csv(
            u2c_dir / "flight_estimator_innovations_0.csv",
            "timestamp,gps_hvel[0],gps_hvel[1],gps_hpos[0],gps_hpos[1],baro_vpos,ev_vpos,mag_field[0]",
            [f"{i * 50_000},0.10,0.12,0.08,0.09,0.11,nan,0.07" for i in range(13)],
        )
        mot_u2c_rows = ["0,nan,nan,nan,nan,nan,nan,nan,nan", "50000,nan,nan,nan,nan,nan,nan,nan,nan"] + [
            f"{(i + 2) * 50_000},0.45,0.46,0.44,0.45,nan,nan,nan,nan" for i in range(11)
        ]
        write_csv(
            u2c_dir / "flight_actuator_motors_0.csv",
            "timestamp,control[0],control[1],control[2],control[3],control[4],control[5],control[6],control[7]",
            mot_u2c_rows,
        )
        write_csv(
            u2c_dir / "flight_sensor_gps_0.csv",
            "timestamp,hdop,eph,satellites_used,fix_type",
            [f"{i * 50_000},0.9,4.2,14,3" for i in range(13)],
        )
        write_csv(
            u2c_dir / "flight_input_rc_0.csv",
            "timestamp,rssi,rc_failsafe,rc_lost",
            [f"{i * 50_000},92,0,0" for i in range(13)],
        )
        u2c_res = run_json(["analyze", "--csv-dir", str(u2c_dir), "--fft-size", "128", "--json"], "W3a_P1_12_u2c")
        for sub_k, sub_st in u2c_res["subsystem_summary"].items():
            assert sub_st == "PASS", (sub_k, sub_st, u2c_res["diagnostics"])
        assert len(u2c_res["subsystems"]["motors"]["per_motor"]) == 4

        # Micro-adjustment #2: active mid-stream NaN in CSV actuator_motors must still fail closed
        bad_mot_csv = write_csv(
            td / "w3a_bad_mot.csv",
            "timestamp,control[0],control[1],control[2],control[3],control[4],control[5],control[6],control[7]",
            [
                "0,nan,nan,nan,nan,nan,nan,nan,nan",
                "100000,0.45,0.45,0.45,0.45,nan,nan,nan,nan",
                "200000,0.45,nan,0.45,0.45,nan,nan,nan,nan",
            ],
        )
        assert_bad_bin(["analyze", "--csv", str(bad_mot_csv)], "Mid-stream NaN")

        # Pattern precedence: estimator_status beats estimator_innovations regardless of alphabetical order
        prec_dir = td / "prec_dir"
        prec_dir.mkdir()
        write_csv(prec_dir / "flight_estimator_innovations_0.csv", "timestamp,gps_hvel[0]", ["0,0.1", "100000,0.1"])
        write_csv(prec_dir / "flight_estimator_status_0.csv", "timestamp,vel_test_ratio", ["0,0.8", "100000,0.8"])
        prec_res = run_json(["analyze", "--csv-dir", str(prec_dir), "--json"], "W3a_P1_12_prec")
        assert prec_res["subsystems"]["ekf"]["status"] == "CAUTION", prec_res["subsystems"]["ekf"]

        # W3a / P2-01 + D-18c: distinct-instance cap rejects 500 instances while per-instance --max-rows bounds flood
        df_500_esc = (
            df_fmt(9, 3 + 8 + 2 + 4, "ESC", "QHi", "TimeUS,Instance,RPM")
            + df_fmt(4, 3 + 8 + 8, "BAT", "Qff", "TimeUS,Volt,Curr")
            + b"".join(df_msg(9, struct.pack("<QHi", i * 1000, i % 500, 5000)) for i in range(500))
            + b"".join(df_msg(4, struct.pack("<Qff", i * 100_000, 24.0, 10.0)) for i in range(5))
        )
        assert_bad_bin(["analyze", "--log", wb("w3a_esc500.bin", df_500_esc), "--max-rows", "10"], "instances")
        df_single_esc_flood = (
            df_fmt(9, 3 + 8 + 2 + 4, "ESC", "QHi", "TimeUS,Instance,RPM")
            + b"".join(df_msg(9, struct.pack("<QHi", i * 1000, 0, 5000)) for i in range(20))
        )
        assert_bad_bin(["analyze", "--log", wb("w3a_esc_flood.bin", df_single_esc_flood), "--max-rows", "10"], "max-rows")
        df_40_inst = (
            df_fmt(9, 3 + 8 + 2 + 4, "ESC", "QHi", "TimeUS,Instance,RPM")
            + b"".join(df_msg(9, struct.pack("<QHi", i * 1000, i, 5000)) for i in range(40))
        )
        assert_bad_bin(["analyze", "--log", wb("w3a_esc40.bin", df_40_inst), "--max-rows", "1000"], "instances")

        # W3a / P2-03: multi-rate unified CSV, ctun.tho 0..1000 normalization & HDOP threshold ordering
        mr_rows: list[str] = []
        for i in range(256):
            t = i * 0.005
            gx = 0.05 * math.sin(2.0 * math.pi * 40.0 * t)
            rpm_s = "5400" if (i % 16 == 0) else ""
            tho_s = "450" if (i % 16 == 0) else ""
            rssi_s = "85" if (i % 8 == 0) else ""
            fs_s = "1" if i == 40 else ("0" if (i % 32 == 0) else "")
            mr_rows.append(f"{t:.6f},{gx:.6f},0.0,0.0,{rpm_s},{tho_s},{rssi_s},{fs_s}")
        mr_csv = write_csv(td / "w3a_multirate.csv", "time_s,gyro_x,gyro_y,gyro_z,rpm,ctun.tho,rc_rssi,rc_failsafe", mr_rows)
        mr_res = run_json(["analyze", "--csv", str(mr_csv), "--fft-size", "128", "--json"], "W3a_P2_03_mr")
        assert mr_res["subsystems"]["fft"]["fundamental_hz"]["source"] == "rpm_channel"
        assert mr_res["subsystems"]["fft"]["notch_recommendations"]["ardupilot"]["INS_HNTCH_MODE"] == 3
        assert abs(mr_res["subsystems"]["fft"]["notch_recommendations"]["ardupilot"]["INS_HNTCH_REF"] - 1.0) < 1e-6
        assert mr_res["subsystems"]["rc"]["failsafe_count"] == 1
        assert mr_res["subsystems"]["rc"]["status"] == "FAIL"

        # D-02: paired MODE=1 (throttle only, no RPM) vs --has-esc-telemetry (MODE=3, REF=1.0)
        m1_rows = [
            f"{i * 0.005:.6f},{0.05 * math.sin(2.0 * math.pi * 40.0 * i * 0.005):.6f},0.0,0.0,{'450' if i % 16 == 0 else ''}"
            for i in range(256)
        ]
        m1_csv = write_csv(td / "w3a_mode1.csv", "time_s,gyro_x,gyro_y,gyro_z,ctun.tho", m1_rows)
        m1_res = run_json(["analyze", "--csv", str(m1_csv), "--fft-size", "128", "--json"], "D02_mode1")
        m1_ap = m1_res["subsystems"]["fft"]["notch_recommendations"]["ardupilot"]
        assert m1_ap["INS_HNTCH_MODE"] == 1 and abs(m1_ap["INS_HNTCH_REF"] - 0.45) < 1e-6, m1_ap
        m3_res = run_json(["analyze", "--csv", str(m1_csv), "--fft-size", "128", "--has-esc-telemetry", "--json"], "D02_mode3_flag")
        m3_ap = m3_res["subsystems"]["fft"]["notch_recommendations"]["ardupilot"]
        assert m3_ap["INS_HNTCH_MODE"] == 3 and abs(m3_ap["INS_HNTCH_REF"] - 1.0) < 1e-6, m3_ap

        assert_bad_bin(["analyze", "--csv", str(gps_ma_csv), "--gnss-hdop-p95-fail", "4.0", "--gnss-hdop-max-fail", "3.0"], "Inverted")

        # Wave 2 (v2.2): D-15, D-18a..f, D-20a..d, G-08
        # D-15: GNSS fix-loss rows with hdop=NaN must NOT be dropped
        gnss_loss_chunks = [
            ulog_hdr(1, 0), ulog_b(),
            ulog_f("vehicle_gps_position", "uint64_t timestamp;uint8_t fix_type;uint8_t satellites_used;float hdop;"),
            ulog_a(0, 1, "vehicle_gps_position"),
        ]
        for i in range(100):
            ts = (i + 1) * 200_000
            if 40 <= i < 50:
                gnss_loss_chunks.append(ulog_d(1, struct.pack("<QBBf", ts, 0, 0, nan_f)))
            else:
                gnss_loss_chunks.append(ulog_d(1, struct.pack("<QBBf", ts, 3, 12, 0.9)))
        gl_res = run_json(["analyze", "--log", wb("w2_gnss_loss.ulg", b"".join(gnss_loss_chunks)), "--json"], "D15_gnss_loss")
        assert gl_res["subsystems"]["gnss"]["status"] == "FAIL", gl_res["subsystems"]["gnss"]
        assert gl_res["subsystems"]["gnss"]["fix_loss_count"] == 10, gl_res["subsystems"]["gnss"]
        assert gl_res["subsystems"]["gnss"]["nsats_min"] == 0, gl_res["subsystems"]["gnss"]
        assert gl_res["flight_ready"] is False

        # D-18a: PX4 battery_status current_a == -1.0 sentinel ignored
        bneg_chunks = [
            ulog_hdr(1, 0), ulog_b(),
            ulog_f("battery_status", "uint64_t timestamp;float voltage_v;float current_a;"),
            ulog_a(0, 1, "battery_status"),
        ]
        for i in range(40):
            bneg_chunks.append(ulog_d(1, struct.pack("<Qff", (i + 1) * 100_000, 22.2 - 0.01 * i, -1.0)))
        bn_res = run_json(["battery", "--log", wb("w2_bat_neg1.ulg", b"".join(bneg_chunks)), "--cells-s", "6", "--json"], "D18a_neg1")
        assert bn_res["battery"]["i_mean_a"] is None and bn_res["battery"]["mah_used"] is None, bn_res["battery"]

        # D-18b: actuator_outputs always-zero AUX filtered (PASS), mid-flight motor drop to 0.0 kept (FAIL)
        ao_aux_chunks = [
            ulog_hdr(1, 0), ulog_b(),
            ulog_f("actuator_outputs", "uint64_t timestamp;uint32_t noutputs;float[8] output;"),
            ulog_a(0, 1, "actuator_outputs"),
        ]
        for i in range(40):
            ao_aux_chunks.append(ulog_d(1, struct.pack("<QI8f", (i + 1) * 50_000, 8, 1450.0, 1450.0, 1450.0, 1450.0, 0.0, 0.0, 0.0, 0.0)))
        ao_aux = run_json(["analyze", "--log", wb("w2_ao_aux.ulg", b"".join(ao_aux_chunks)), "--json"], "D18b_aux")
        assert ao_aux["subsystems"]["motors"]["status"] == "PASS", ao_aux["subsystems"]["motors"]
        assert len(ao_aux["subsystems"]["motors"]["per_motor"]) == 4, ao_aux["subsystems"]["motors"]

        ao_drop_chunks = [
            ulog_hdr(1, 0), ulog_b(),
            ulog_f("actuator_outputs", "uint64_t timestamp;uint32_t noutputs;float[4] output;"),
            ulog_a(0, 1, "actuator_outputs"),
        ]
        for i in range(40):
            m4 = 0.0 if i >= 10 else 1450.0
            ao_drop_chunks.append(ulog_d(1, struct.pack("<QI4f", (i + 1) * 50_000, 4, 1450.0, 1450.0, 1450.0, m4)))
        ao_drop = run_json(["analyze", "--log", wb("w2_ao_drop.ulg", b"".join(ao_drop_chunks)), "--json"], "D18b_drop")
        assert ao_drop["subsystems"]["motors"]["status"] == "FAIL", ao_drop["subsystems"]["motors"]

        # D-18c: DataFlash 3-IMU --max-rows 100 succeeds (40 rows/instance <= 100)
        imu3_chunks = [df_fmt(129, 3 + 8 + 1 + 12, "IMU", "QBfff", "TimeUS,I,GyrX,GyrY,GyrZ")]
        for i in range(40):
            ts = (i + 1) * 10_000
            for inst in (0, 1, 2):
                imu3_chunks.append(df_msg(129, struct.pack("<QBfff", ts, inst, 0.01, -0.01, 0.0)))
        imu3_res = run_json(["analyze", "--log", wb("w2_imu3.bin", b"".join(imu3_chunks)), "--imu-instance", "0", "--max-rows", "100", "--json"], "D18c_3imu")
        assert imu3_res["input_summary"]["instances_selected"]["imu"] == 0

        # D-18d: --rc-csv rcin.csv does not hijack motors
        rcin_csv = write_csv(
            td / "w2_rcin.csv",
            "TimeUS,C1,C2,C3,C4,C5,C6,C7,C8",
            [f"{(i + 1) * 50000},1500,1500,1000,1500,2000,1000,1500,1500" for i in range(30)],
        )
        rcin_res = run_json(["analyze", "--rc-csv", str(rcin_csv), "--json"], "D18d_rcin")
        assert rcin_res["subsystems"]["motors"]["status"] == "NOT_PRESENT", rcin_res["subsystems"]["motors"]

        # D-18e: CSV ulog2csv NaN in hdop preserves fix_type=0 failure rows
        nan_csv = write_csv(
            td / "w2_ulog2csv_nan.csv",
            "time_s,fix_type,satellites_used,hdop",
            [f"{i * 0.2:.2f},{'0' if i < 5 else '3'},{'0' if i < 5 else '12'},{'nan' if i < 5 else '0.9'}" for i in range(20)],
        )
        nc_res = run_json(["analyze", "--csv", str(nan_csv), "--json"], "D18e_nan_csv")
        assert nc_res["subsystems"]["gnss"]["status"] == "FAIL" and nc_res["subsystems"]["gnss"]["fix_loss_count"] == 5

        # D-18f: ULog DATA_APPENDED skips trailing truncated frame cleanly into appended section
        uh = ulog_hdr(1, 0)
        uf = ulog_f("battery_status", "uint64_t timestamp;float voltage_v;")
        ua = ulog_a(0, 1, "battery_status")
        ud1 = ulog_d(1, struct.pack("<Qf", 100_000, 22.0))
        ud2 = ulog_d(1, struct.pack("<Qf", 200_000, 21.9))
        trunc_g = b"\x20\x00D\x01\x02"
        b_len = 3 + 8 + 8 + 24
        app_off = len(uh) + b_len + len(uf) + len(ua) + len(ud1) + len(ud2) + len(trunc_g)
        app_tail = ulog_d(1, struct.pack("<Qf", 300_000, 21.8))
        ub = ulog_b(incompat=bytes([0x01, 0, 0, 0, 0, 0, 0, 0]), offsets=(app_off, 0, 0))
        app_res = run_json(["analyze", "--log", wb("w2_appended.ulg", uh + ub + uf + ua + ud1 + ud2 + trunc_g + app_tail), "--json"], "D18f_appended")
        assert abs(app_res["subsystems"]["battery"]["v_min_v"] - 21.8) < 1e-3, app_res["subsystems"]["battery"]

        # D-20a: .ulg prefers raw voltage_v over voltage_filtered_v
        vf_chunks = [
            ulog_hdr(1, 0), ulog_b(),
            ulog_f("battery_status", "uint64_t timestamp;float voltage_v;float voltage_filtered_v;float current_a;float current_filtered_a;"),
            ulog_a(0, 1, "battery_status"),
        ]
        for i in range(40):
            vr = 18.0 if i == 20 else 22.0
            vf_chunks.append(ulog_d(1, struct.pack("<Qffff", (i + 1) * 100_000, vr, 21.0, 10.0, 10.0)))
        vf_res = run_json(["battery", "--log", wb("w2_bat_raw.ulg", b"".join(vf_chunks)), "--cells-s", "6", "--json"], "D20a_raw_v")
        assert abs(vf_res["battery"]["v_min_v"] - 18.0) < 1e-3 and vf_res["battery"]["status"] == "FAIL"

        # D-20b: _analyze_rc auto ignores single -2 glitch when median >= 0
        rc_glitch = write_csv(td / "w2_rc_glitch.csv", "time_s,rssi", [f"{i * 0.1:.2f},{'-2' if i == 5 else '0'}" for i in range(25)])
        rg_res = run_json(["analyze", "--csv", str(rc_glitch), "--json"], "D20b_rc_glitch")
        assert rg_res["subsystems"]["rc"]["rssi_mode"] == "pct" and rg_res["subsystems"]["rc"]["status"] == "FAIL"

        # D-20c: --min-active-curr-a respected (no fallback to low-current rows)
        bat_lo = write_csv(
            td / "w2_bat_lo.csv",
            "time_s,volt,curr",
            [f"{i * 0.2:.2f},{22.0 - 0.05 * (12.0 if i < 3 else 2.0):.3f},{12.0 if i < 3 else 2.0:.1f}" for i in range(20)],
        )
        bl_res = run_json(["battery", "--csv", str(bat_lo), "--min-active-curr-a", "10.0", "--json"], "D20c_min_active")
        assert bl_res["battery"]["pack_ir_estimable"] is False, bl_res["battery"]

        # D-20d: FFT on acc_x does not apply gyro rad/s FAIL gate
        acc_csv = write_csv(
            td / "w2_fft_acc.csv",
            "time_s,gyro_x,gyro_y,gyro_z,acc_x",
            [f"{i * 0.002:.6f},0.0,0.0,0.0,{1.0 * math.sin(2.0 * math.pi * 80.0 * i * 0.002):.4f}" for i in range(256)],
        )
        fa_res = run_json(["fft", "--csv", str(acc_csv), "--columns", "acc_x", "--json"], "D20d_fft_acc")
        assert fa_res["fft"]["status"] == "PASS", fa_res["fft"]

        # G-08: log_analyzer.main() narrows except tuple and includes struct.error
        la_src_txt = (ROOT / "skills/flight-log-analysis/scripts/log_analyzer.py").read_text(encoding="utf-8")
        main_exc = la_src_txt.split("def main()", 1)[1]
        assert "struct.error" in main_exc and "AttributeError" not in main_exc and "KeyError" not in main_exc

