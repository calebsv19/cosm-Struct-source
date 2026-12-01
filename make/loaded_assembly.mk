# Explicit additive headless development lane; default app/installed inputs stay intact.
LOADED_CORE := $(addprefix $(SHARED_ROOT)/core/core_structural/src/,core_structural_brace.c core_structural_loaded_frame.c core_structural_loaded_frame_element.c core_structural_loaded_frame_solve.c core_structural_distributed_equilibrium.c core_structural_brace_stability.c)
LOADED_BINARY := $(BUILD_DIR)/bin/structural_sim_loaded_frame
LOADED_IDENTITY := --output $(BUILD_DIR)/loaded_identity.json --binary $(LOADED_BINARY) --compiler $(CC) --flags '$(CPPFLAGS) $(CFLAGS) $(LDFLAGS); cJSON-only: -Wno-deprecated-declarations' --inputs $(filter-out src/main.c,$(SOURCES)) $(LOADED_CORE) src/loaded_assembly/cli.c $(HEADERS) $(SHARED_ROOT)/core/core_structural/include/core_structural_loaded_frame.h $(SHARED_ROOT)/core/core_structural/src/core_structural_loaded_frame_internal.h make/loaded_assembly.mk VERSION tools/build_identity.py
.PHONY: loaded-frame
loaded-frame: $(LOADED_BINARY)
$(LOADED_BINARY): FORCE
	@mkdir -p $(BUILD_DIR)/bin
	python3 -B tools/build_identity.py --mode capture $(LOADED_IDENTITY)
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) -Wno-deprecated-declarations -c $(JSON_SOURCE) -o $(JSON_OBJECT)
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) $(filter-out src/main.c $(JSON_SOURCE),$(SOURCES)) $(LOADED_CORE) src/loaded_assembly/cli.c $(JSON_OBJECT) $(LDFLAGS) -o $@
	python3 -B tools/build_identity.py --mode finalize $(LOADED_IDENTITY)
