# Interactive beam experiments

model.c owns fresh thermoelastic parameter translation. plastic.c owns the persistent fixed-topology plastic session through existing shared create/step/read contracts; it implements no constitutive law. worker.c coalesces elastic previews but retains plastic commands in a128-slot FIFO. Only explicit reset/preset epochs discard admitted pending commands. controller.c owns requested/accepted revisions, unload/cycle controls and virgin reset. draw.c renders accepted geometry, plastic/thermal fields and controls. main.m owns native lifecycle. live_proof.c/plastic_proof.c/thermoplastic_proof.c are opt-in production-event acceptance observers. Core owns equilibrium, directional tangent selection and atomic material publication.

presets.c owns compact-list geometry, scroll bounds and scrollbar/hit math; browser input/rendering use the same layout.

The two live plastic presets share ordered force / prescribed-temperature input. The restrained preset fixes both ends; the cantilever admits free expansion and curvature. Mean temperature is -100..200 C; gradients are +/-40 K free and +/-160 K restrained. Unload holds accepted temperature; C ramps to reference temperature while holding accepted force. R creates a virgin owner. A failed target preserves all material points; cumulative refusal diagnostics survive overwritten presentation completions. Solver bounds still apply to history-dependent combined states.

material.c owns profile setup Open/Save, private native preview, virgin epoch publication and setup-only copy semantics. src/materials owns strict authoring translation and the bounded native ordered-run adapter; existing core owns every constitutive/equilibrium update. Profile data travels by value in the FIFO.
