# TS9 thermal/plastic demonstrators

These explicit JSON mappings and empty beam templates bind the included real
Thermal observation export. See ../../docs/thermal_plastic_history.md for commands,
producer identity requirements, exact time policy, editing and frozen inspection.
The four mappings are free, restrained, loaded and elastic. They share one accepted
heat/cool history; mechanical E/yield/hardening/Tref/alpha are independently authored.
The loaded member holds its axial tip, heats under bending moment, cools and unloads.
The elastic control uses the same commands and higher yield. No calibrated-material
or temperature-dependent weakening claim is made. Regenerate through
`tools/thermal_plastic_example.py` for a different qualified Thermal validator engine.
