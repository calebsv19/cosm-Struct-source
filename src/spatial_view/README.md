# Frozen spatial/thermal inspection

view.c validates and publishes frozen inputs, owns camera fitting/projection,
selection and frame stepping. input.c keeps existing keyboard/domain actions and
camera/timeline input. control.c, thermal/assembly helpers and session.c retain
comparison, linked fields, display persistence and inspection-session policy.
main.m owns reader/window lifecycle. render.c draws accepted data without a solve.

ui.c and ui_layout.h adapt the retained ordinary shared UI helpers to this host:
measured frame-owned labels, toolbar state, visible timeline and interruption.
The source generation counter affects held UI state only. Playback reads saved
frames; no solver or thermal advancement is introduced. The supported host
minimum remains 1050 x 650 logical pixels.

The source-bound UI runner tools/test_ordinary_controls.py accepts --test-source
and repeated --test-argument options; use a fresh --output directory and a fresh
qualified --gui-build for tests/spatial_ui_test.c and the existing thermal drivers.
