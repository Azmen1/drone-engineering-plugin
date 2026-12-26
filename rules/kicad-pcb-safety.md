---
trigger: glob
globs: "**/*.kicad_sch, **/*.kicad_pcb, **/*.kicad_pro, **/*.kicad_sym, **/*.kicad_mod, **/*.kicad_dru, **/*.kicad_prl, **/*.net, **/*.PcbDoc, **/*.SchDoc"
description: Safety and layout guardrails when editing or reviewing KiCad UAV schematics and PCBs.
---

- Verify voltage and current derating (`>= 1.5x` peak rail rating on wide-input buck regulators/TVS for LiPo/ESC inductive kickback).
- Keep high `di/dt` switching loops and high-current battery/ESC traces physically isolated from IMUs, barometers, magnetometers, and analog `VDDA/VREF+` references.
- Isolate mounting holes electrically (or keep sufficient clearance/creepage from `VBAT+`) when mounting onto conductive carbon-fiber frames.
- Never invent IC part numbers, pinouts, or package footprints—flag unverified pins for datasheet inspection.
- Confirm ERC and DRC checks are clean before signing off on fabrication outputs.
