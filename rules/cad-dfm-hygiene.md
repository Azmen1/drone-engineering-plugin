---
trigger: glob
globs: "**/*.scad, **/*.FCStd, **/*.FCMacro, **/*.fcmacro, **/*.step, **/*.stp, **/*.stl, **/*.3mf, **/*.dxf, **/*.iges, **/*.igs, **/*.obj, **/*.amf, **/*.f3d, **/*.SLDPRT, **/*.SLDASM"
description: Parametric CAD, DFM, and carbon-insulation guardrails for UAV mechanical files.
---

- Keep key UAV dimensions parametric at the top of CAD scripts and state units explicitly (`mm`).
- Follow standard UAV mounting patterns (`20x20`, `30.5x30.5`, `45x45` mm stacks; `16x16`, `16x19`, `19x19`, `25x25` mm motor circles) and leave shaft/circlip center bore clearance.
- Enforce `>= 2.5x` hole-diameter edge distance on structural CFRP plates, and account for electrical insulation clearances between bare carbon and electronics/power rails.
- Specify FDM print orientation aligned with primary load paths so tensile/bending stresses do not rely on Z-layer adhesion.
