# Explicit additive headless development lane; default app/installed inputs stay intact.
NONLINEAR_CORE := $(addprefix $(SHARED_ROOT)/core/core_structural/src/,core_structural_nonlinear_frame_events.c core_structural_nonlinear_frame_accuracy.c core_structural_nonlinear_frame_rk5.c core_structural_nonlinear_frame_substep.c core_structural_brace.c core_structural_nonlinear_frame_braces.c core_structural_loaded_frame.c core_structural_loaded_frame_element.c core_structural_loaded_frame_solve.c core_structural_distributed_equilibrium.c core_structural_brace_stability.c core_structural_nonlinear_frame.c core_structural_nonlinear_frame_step.c core_structural_nonlinear_frame_fields.c)
NONLINEAR_BINARY := $(BUILD_DIR)/bin/structural_sim_nonlinear_frame
NONLINEAR_IDENTITY := --output $(BUILD_DIR)/nonlinear_identity.json --binary $(NONLINEAR_BINARY) --compiler $(CC) --flags '$(CPPFLAGS) $(CFLAGS) $(LDFLAGS); cJSON-only: -Wno-deprecated-declarations' --inputs $(filter-out src/main.c,$(SOURCES)) $(NONLINEAR_CORE) src/nonlinear_assembly/cli.c $(HEADERS) $(SHARED_ROOT)/core/core_structural/include/core_structural_loaded_frame.h $(SHARED_ROOT)/core/core_structural/src/core_structural_loaded_frame_internal.h $(SHARED_ROOT)/core/core_structural/include/core_structural_nonlinear_frame.h $(SHARED_ROOT)/core/core_structural/src/core_structural_nonlinear_frame_internal.h make/nonlinear_assembly.mk VERSION tools/build_identity.py
.PHONY: nonlinear-frame
nonlinear-frame: $(NONLINEAR_BINARY)
$(NONLINEAR_BINARY): FORCE
	@mkdir -p $(BUILD_DIR)/bin
	python3 -B tools/build_identity.py --mode capture $(NONLINEAR_IDENTITY)
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) -Wno-deprecated-declarations -c $(JSON_SOURCE) -o $(JSON_OBJECT)
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) $(filter-out src/main.c $(JSON_SOURCE),$(SOURCES)) $(NONLINEAR_CORE) src/nonlinear_assembly/cli.c $(JSON_OBJECT) $(LDFLAGS) -o $@
	python3 -B tools/build_identity.py --mode finalize $(NONLINEAR_IDENTITY)
