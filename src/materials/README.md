# Material authoring adapters

profile.c admits closed bounded libraries and one compatible assignment, exposes metadata/resolved readback and translates to existing native material/model structs. beam_document.c admits the fixed live-beam setup. beam_run.c replays bounded ordered controls through core_structural without implementing a constitutive law. Native safe experiment file parsing is shared in document/experiment_read.c. No shared API/version change.
