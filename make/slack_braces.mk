# Explicit headless development target; does not replace installed controls.
include make/nonlinear_assembly.mk
SLACK_CORE := src/slack_braces/sections.c src/slack_braces/accuracy.c
SLACK_HEADERS := src/slack_braces/sections.h src/slack_braces/accuracy.h
SLACK_BINARY := $(BUILD_DIR)/bin/structural_sim_slack_braces
SLACK_IDENTITY := --output $(BUILD_DIR)/slack_identity.json --binary $(SLACK_BINARY) --compiler $(CC) --flags '$(CPPFLAGS) $(CFLAGS) $(LDFLAGS)' --inputs $(filter-out src/main.c,$(SOURCES)) $(NONLINEAR_CORE) $(SLACK_CORE) src/slack_braces/cli.c $(HEADERS) $(SHARED_ROOT)/core/core_structural/src/core_structural_loaded_frame_internal.h $(SHARED_ROOT)/core/core_structural/src/core_structural_nonlinear_frame_internal.h make/nonlinear_assembly.mk make/slack_braces.mk $(SLACK_HEADERS) tools/build_identity.py VERSION
.PHONY: slack-braces
slack-braces: FORCE
	@mkdir -p $(BUILD_DIR)/bin
	python3 -B tools/build_identity.py --mode capture $(SLACK_IDENTITY)
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) -Wno-deprecated-declarations -c $(JSON_SOURCE) -o $(JSON_OBJECT)
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) $(filter-out src/main.c $(JSON_SOURCE),$(SOURCES)) $(NONLINEAR_CORE) $(SLACK_CORE) src/slack_braces/cli.c $(JSON_OBJECT) $(LDFLAGS) -o $(SLACK_BINARY)
	python3 -B tools/build_identity.py --mode finalize $(SLACK_IDENTITY)
