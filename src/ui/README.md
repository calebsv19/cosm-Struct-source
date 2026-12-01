# Authored 2D workbench UI

controls.c/h adapts the existing ordinary interaction, painting and font helpers to authored2D studies and saved dynamic histories. Stable control IDs and logical-pixel bounds feed input and drawing. Discrete controls dispatch existing history/navigation actions; study_controller remains the owner of validation and worker policy. Source/geometry/focus interruption cancels held controls. The history timeline uses the same bounds for drawing and held nearest-sample scrubbing.

shell.c owns viewport/inspector/status composition and frame-owned measured labels. Numerical fields, accepted snapshots and saved schemas keep their existing owners. The supported minimum remains900 x560. See docs/ui_rollout.md for current evidence and remaining acceptance.
