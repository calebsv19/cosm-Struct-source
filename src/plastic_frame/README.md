`geometry.c` admits optional corotational documents, exposes spectrum metadata and shares actual-scale point evaluation with the viewport/projection. `geometry_draw/proof` own native readouts/acceptance. Shared core owns all finite-rotation force/tangent, stability, mass and history. See docs/large_deformation_frame.md.

Progressive response is separated into progressive.c (document/run adapter), progressive_result.c (generalized motion/events), progressive_draw.c and progressive_proof.c. Shared core owns all integration, release and history meaning. See docs/progressive_failure.md.

`joint_failure.c` owns nested failure JSON and one-frame replay; `joint_failure_draw/proof` own accepted readouts and native acceptance. The shared joint_failure owner owns location, release, equilibrium and rollback.

# Connected plastic frame adapter

`document` validates the bounded JSON and resolves existing material profiles;
`result` serializes copied native results. `worker` owns ordered private core
history and epoch/revision publication. `control` owns opening, setup copies,
interaction and pacing. `draw` derives the viewport from accepted results using
existing kit_render/kit_ui chrome and frame-owned text. `proof` is an opt-in
native acceptance driver. Mechanics remain in core_structural; no UI-side solve.
See ../../docs/plastic_frame_experiments.md for bounds and history/save semantics.

`motion` admits/replays optional bounded post-break dynamics; `motion_control` paces accepted physical ticks at quarter-speed; `motion_proof` drives native acceptance. Numerical integration remains in shared/core/core_structural frame_motion owners.

`joint_comparison` owns strict optional comparison admission and three private candidate cases. `joint_control` selects a copied accepted view; `joint_draw` derives endpoint readouts and `joint_proof` drives native acceptance. Spring mechanics and deep point-history clones remain in core_structural.

`joint_yielding.c` admits optional per-case yield/hardening JSON. Shared core owns constitutive trial/commit and retained rotation; joint comparison/draw/proof use that accepted state. See docs/joint_yielding.md.

`section.c` maps the opt-in rectangular composite Lobatto authoring rule to existing explicit core fiber geometry. Defaults retain legacy midpoint arithmetic. It owns no material law or equilibrium; see docs/yield_region_accuracy.md for qualification and exclusions.

`load_bounds.c` owns the optional signed lower-bound schema and excludes unqualified event/dynamic/joint/finite-rotation combinations. Ordinary JSON replay, live worker admission and drag geometry share that declared interval. Default lower bound remains zero; numerical constitutive and equilibrium behavior stays in the shared core. See docs/cyclic_bending_qualification.md.

`stability_history.c` preserves the actual bounded static corotational refusal and copied last accepted state for JSON/MCP inspection. It does not reinterpret tangent modes as physical buckling modes or commit a refused candidate. Cancellation and invalid inputs remain errors. See docs/imperfect_stability_qualification.md.
