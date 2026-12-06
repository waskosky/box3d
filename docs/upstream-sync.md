# Upstream integration, 2026-12-06

Merged `erincatto/box3d` main through
[`c49bcc63b0a4adabab43042cdcafd6cf9d5cedf3`](https://github.com/erincatto/box3d/commit/c49bcc63b0a4adabab43042cdcafd6cf9d5cedf3)
onto downstream `a497d081387f94c7aa724016278c9d8c92bd65b9`, preserving both
histories. This brings the pull-model stepping/task API, motion-lock joints,
manifold allocation cap, recycled-contact/CCD fixes, tire joints/vehicle support,
new regressions and sample fixes. It is a source integration, not a release or
qualification of any consumer's embedded binaries.

## Downstream reconciliation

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

## Consumer API migration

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

## Validation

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

One exact merge candidate receives the complete cross-platform, sanitizer,
Emscripten and sample CI matrix before promotion. Its `[skip ci]` suffix suppresses
duplicate push builds only; the complete workflow is explicitly dispatched for
that commit, and baseline promotion is gated on it. Final source/run identities
and outcomes will be recorded here.

No performance benchmark or hardware/device certification is claimed.
