#!/usr/bin/env python3
"""Automated verification suite for the drone-engineering Antigravity plugin."""

from __future__ import annotations

import argparse

from verify_suite.bridges import check_cross_skill_bridges
from verify_suite.calculators import run_calculator_smoke_tests
from verify_suite.core_checks import (
    check_cli_validator,
    check_components_and_links,
    check_hooks_and_safety_gate,
    check_manifest_and_files,
    check_python_scripts,
)
from verify_suite.export_and_battery import check_battery_optimizer, check_uav_exporter
from verify_suite.flight_log import check_flight_log_analysis
from verify_suite.kicad import check_kicad_audit
from verify_suite.vtol_and_rf import check_fixed_wing_vtol, check_rf_link_budget


def main() -> int:
    parser = argparse.ArgumentParser(description="Automated verification suite for drone-engineering plugin.")
    parser.add_argument("--skip-cli", action="store_true", help="Skip agy CLI strict validator (for CI runners without agy).")
    args = parser.parse_args()

    checks = []
    if not args.skip_cli:
        checks.append(("CLI strict validator", check_cli_validator))
    checks.extend([
        ("Manifest & license", check_manifest_and_files),
        ("Agents, skills, rules & links", check_components_and_links),
        ("Python permissions & syntax", check_python_scripts),
        ("Hooks & safety gate", check_hooks_and_safety_gate),
        ("Calculator numerical smoke tests", run_calculator_smoke_tests),
        ("UAV exporter (Phase 2)", check_uav_exporter),
        ("Battery pack optimizer (Phase 3)", check_battery_optimizer),
        ("Fixed-wing & QuadPlane calculator (Phase 4)", check_fixed_wing_vtol),
        ("RF link budget, Fresnel & EMI coexistence (Phase 5)", check_rf_link_budget),
        ("Flight log analyzer (Phase 6a + 6b)", check_flight_log_analysis),
        ("KiCad S-expression auditor (Phase 7)", check_kicad_audit),
        ("Cross-skill E2E bridges", check_cross_skill_bridges),
    ])
    for label, fn in checks:
        fn()
        print(f"[PASS] {label}")
    print("\nAll plugin verification checks passed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

