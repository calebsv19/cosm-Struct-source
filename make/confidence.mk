# Explicit additive headless development lane; default app/installed inputs stay intact.
CONFIDENCE_CORE := $(addprefix $(SHARED_ROOT)/core/core_structural/src/,core_structural_brace.c core_structural_loaded_frame.c core_structural_loaded_frame_element.c core_structural_loaded_frame_solve.c core_structural_distributed_equilibrium.c core_structural_brace_stability.c)
CONFIDENCE_BINARY := $(BUILD_DIR)/bin/structural_sim_confidence_modes
CONFIDENCE_IDENTITY := --output $(BUILD_DIR)/confidence_modes_identity.json --binary $(CONFIDENCE_BINARY) --compiler $(CC) --flags '$(CPPFLAGS) $(CFLAGS) $(LDFLAGS); cJSON-only: -Wno-deprecated-declarations' --inputs $(filter-out src/main.c,$(SOURCES)) $(CONFIDENCE_CORE) src/confidence/modes.c $(HEADERS) $(SHARED_ROOT)/core/core_structural/include/core_structural_loaded_frame.h $(SHARED_ROOT)/core/core_structural/src/core_structural_loaded_frame_internal.h make/confidence.mk VERSION tools/build_identity.py
.PHONY: confidence-modes
confidence-modes: $(CONFIDENCE_BINARY)
$(CONFIDENCE_BINARY): FORCE
	@mkdir -p $(BUILD_DIR)/bin
	python3 -B tools/build_identity.py --mode capture $(CONFIDENCE_IDENTITY)
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) -Wno-deprecated-declarations -c $(JSON_SOURCE) -o $(JSON_OBJECT)
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) $(filter-out src/main.c $(JSON_SOURCE),$(SOURCES)) $(CONFIDENCE_CORE) src/confidence/modes.c $(JSON_OBJECT) $(LDFLAGS) -o $@
	python3 -B tools/build_identity.py --mode finalize $(CONFIDENCE_IDENTITY)
