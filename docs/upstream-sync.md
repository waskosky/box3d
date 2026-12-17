# Upstream integration

## 2026-12-17 — buoyancy and impact velocities

Merged [`erincatto/box3d` through `804557e`](https://github.com/erincatto/box3d/commit/804557eb957ae77454c33f09b34a23bd4ffb0708)
onto downstream [`3580f88`](https://github.com/waskosky/box3d/commit/3580f88c5c23218c8bf2383fa1963ac787aa12ad).
The two changes since `c49bcc6` applied without source conflicts:

- [#262](https://github.com/erincatto/box3d/pull/262) adds per-shape
  buoyancy for spheres, capsules and convex hulls. Wind now limits forces
  internally; remove the former `maxSpeed` argument from `b3Shape_ApplyWind`.
  The recording format is now **9.12**; snapshot layout stays **14**.
  Use the matching old player for 8.x recordings.
- [#264](https://github.com/erincatto/box3d/pull/264) adds both bodies'
  incoming linear and angular velocities to `b3ContactHitEvent`. Recompile
  consumers with matching headers and libraries because the event size changed.

On Intel macOS all 32 native suites passed in both Release float and
assertion-enabled RelWithDebInfo double precision, including threaded
buoyancy replay, hit events, determinism, surface contacts and 806/806
CCD controls per build. No golden values or test thresholds changed.
This sync does not change existing consumer pins or qualify their binaries.

## 2026-12-06 — task API, motion locks and vehicles

Merged `erincatto/box3d` main through
[`c49bcc63b0a4adabab43042cdcafd6cf9d5cedf3`](https://github.com/erincatto/box3d/commit/c49bcc63b0a4adabab43042cdcafd6cf9d5cedf3)
onto downstream `a497d081387f94c7aa724016278c9d8c92bd65b9`, preserving both
histories. This brings the pull-model stepping/task API, motion-lock joints,
manifold allocation cap, recycled-contact/CCD fixes, tire joints/vehicle support,
new regressions and sample fixes. It is a source integration, not a release or
qualification of any consumer's embedded binaries.

### Downstream reconciliation

- Keep moving-mesh triangle bounds in mesh-local coordinates, safe joint-partner
  waking before body-type changes, and static-only-shape rejection without
  leaving the world locked. Their existing regressions remain enabled.
- Keep finite-segment broad-phase queries, opt-in two-sided mesh rays,
  allocation-free awake enumeration, rounded-volume closest points and unlimited
  real CCD sensor hits clipped against the final solid impact.
- Port non-moving surface velocity and full-tick friction reporting to upstream's
  rewritten scalar overflow path; retain the wide convex and mesh implementations.
  `SurfaceContactTest` still checks actual overflow, all supported SIMD widths,
  angular carry, momentum totals and the no-normal-motor contract.
- Adopt upstream's shallow post-TOI rigid-contact response and TOI target rather
  than layering the superseded downstream positive gap onto it. Keep the solid
  mesh/heightfield rest offset and all 806 CCD response/sensor controls.
- Upstream now contains the thin-hull and material-recycling corrections we had
  backported; retain its current implementations and all associated coverage.
- Assign downstream `QueryOverlapRay` recording opcode `0x73`: upstream uses its
  former `0x71` for tire braking and `0x72` for hinge spring torque. Both writer
  and reader use the shared manifest. Recording round-trip tests remain enabled.
- Advance the combined snapshot layout to **14** and recording format to **8.12**.
  Do not reuse either parent's incompatible snapshot identity or bypass layout
  rejection. Surface callback/state remains host-owned and is not recorded.

The merged float ragdoll golden changes to step **375**, hash **0xD09967F7** with
the retained solid mesh rest offset. Other float goldens match current upstream.
The double-precision ragdoll golden is step **428**, hash **0x99253C9C**.
Worker-count and SIMD equality checks remain enabled. Cross-platform values
must also be checked before baseline promotion.

### Consumer API migration

This update intentionally retains upstream's API changes, not compatibility
overlays. Native consumers must rebuild and migrate before changing their pin:

- Task enqueue's fourth argument is `b3TaskType`, not a task-name string. The new
  pull/phase API and optional-finish-task protocol require deliberate scheduler
  integration; do not substitute a signature cast.
- Per-body `b3MotionLocks` and its getters/setters are removed. Use the supported
  motion-lock joint APIs for constrained translation/planar rotation, and
  `fixedRotation` / `b3Body_SetFixedRotation` for fully fixed rotation. Arbitrary
  partial angular-lock consumers need an explicit semantic mapping, not silently
  dropped flags. Native CCD and surface fixtures now use the fixed-rotation API.
- New recording and internal layouts require matching headers/libraries. Old
  archives, recordings and custom templates do not become compatible by updating
  a submodule reference alone.

An adapter on the old immutable native pin stays there until its API migration,
regressions and matching browser builds are qualified. The fork itself does not
depend on that consumer migration or upstream acceptance.

### Validation

Local macOS x86_64 validation passed the full native suite in Release float and
assertion-enabled RelWithDebInfo double precision, including upstream StepTest,
VehicleTest and all downstream tests. CCD controls pass 806/806 in both builds;
recording, worker-count and SIMD assertions remain enabled and pass.

The initial merge exposed a duplicate recording opcode at compile time and the
expected changed ragdoll goldens at runtime; both were reconciled as described
above. A test launched before relinking used the old executable and is explicitly
excluded. Only logs from the rebuilt binaries count as validation.
Local logs are retained under `box3d-upstream-sync.GkGVIb9W` in the local temporary
evidence directory. No source or acceptance assertions were disabled.

Validated merge source: `f3f34148625d0ae93af2da24be594cd094494a8a`.
[Complete native qualification](https://github.com/waskosky/box3d/actions/runs/47653112000)
passed all **19 jobs**, including ASan, MSan, TSan, float/double precision,
optimized builds, scalar ARM64, Emscripten and static/dynamic samples.

The first Windows x64 ASan job reached the ten-minute job limit after passing
the vehicle tests and most final world checks. Only that unchanged job was
retried; it completed the full suite successfully. The other eighteen passing
jobs were retained, no timeout/physics thresholds were relaxed, and no source
changes were needed. The final workflow result is success (attempt 2).

`main` was fast-forwarded to this exact validated merge. The merge's `[skip ci]`
suffix suppresses duplicate push builds only; the full workflow was explicitly
dispatched before promotion. Subsequent qualification-note edits are docs-only.
The temporary validation branch can be retired: its source/history is preserved
by this merge on `main`.

No performance benchmark or hardware/device certification is claimed.
