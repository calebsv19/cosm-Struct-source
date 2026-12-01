# Native beam history boundary

history.c validates authored history documents and replays them through the shared
P3/P4 owner. io.c owns bounded regular-file reads and accepted-state JSON readback.
view.c owns solver-free playback, selection, field values and ranges. draw.c owns
rendering, including stable frame-local text storage. main.m owns the native window,
file panel and event loop. Existing 2D/spatial/elastic inspection paths are separate.

No core numerical implementation is copied into this app subtree. The native build
links a fresh task-owned core_structural archive against the retained GUI libraries.

The UI rollout adds controls.c for shared button interaction and history action
routing, and layout.h for common drawing/picking regions. Timeline scrubbing and
camera capture cancel on window/source interruption. Existing view.c keeps
playback, field values and accepted-state ownership; draw.c uses measured labels.
Both the preset lab and standalone history window use this same adapter.

TS9 import policy lives in tools/ss9/plastic_contract.py and plastic_history.py. frozen.c reads bounded hash-bound accepted frames without numerical create/step. The separate src/beam_history_cli batch adapter uses this existing history owner for execution, including cancellation. No new numerical law is implemented here.
