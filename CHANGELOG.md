# Changelog

## Unreleased — SS2 completion (2026-10-13)

Executable OpenSees Q4, independent Q2 continuum/refinement, orthotropic and
boundary/resource qualification pass. core source0.4.1 fixes failed recovery
diagnostics that previously showed uncomputed residual/balance as zero. Result
metadata identifies the qualified SS2 profile separately from mesh accuracy.
Strict/sanitizer and SS1 regressions pass; program0.1.0 remains unreleased.


## Unreleased — SS2.1–SS2.9 implementation checkpoint (2026-10-13)

core_structural source API0.4.0 adds deterministic Q4 plane-stress membrane
meshing/solving, distributed edge/self-weight loads, boundary/reference supports,
exact/finite attachments, continuum fields/limits and rotated orthotropic laws.
Common CLI/agent/MCP exposes mesh inspection and membrane solve/readback.
Strict/sanitizer implementation checks pass; SS2.10 full qualification remains
unstarted. Program VERSION stays0.1.0; no release/adoption.


## Unreleased — SS1 completion (2026-10-13)

Persistent typed agent and MCP 2025-11-25 stdio commands share one dispatcher with
one-shot CLI and revision-guarded session apply/solve/readback.20 executable
OpenSees 3.8.0 reference cases and actual donor counterexamples qualify the declared
linear frame scope. Strict and ASan/UBSan pass. No release/source adoption.

## Unreleased — SS1.5–SS1.7 development checkpoint

core_structural source API 0.3.0 adds diagonal coincident elastic joints, gravity
and uniform member loads, released-end load/slope recovery, interior response
fields, stress extrema and authored joint/member limits. Strict and sanitizer
verification passes. Program remains0.1.0; no release/source adoption.

## Unreleased — SS1.1–SS1.4 development checkpoint

Shared core_structural source API 0.2.0 adds linear planar frame solving, exact
supports/ties, end releases and failure-preserving numerical readback. Headless
solve-static publishes typed results and admission diagnostics. Program VERSION
remains 0.1.0; no release or source adoption.

## 0.1.0 — initial SS0 development source

Shared descriptor validation, headless capabilities/inspect/validate, guarded
candidate session, strict versioned JSON input and seven-stage lifecycle.
