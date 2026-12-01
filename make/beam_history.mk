# Contained native batch owner; no runtime compilation or GUI dependency.
.PHONY: beam-history
build: beam-history
beam-history: $(BUILD_DIR)/bin/structural_sim_beam_history
BEAM_CORE := $(abspath $(BUILD_DIR))/beam-core
BEAM_INPUTS := src/beam_history_cli/main.c src/beam_view/history.c src/beam_view/io.c src/beam_view/frozen.c src/inspection/snapshot.c
$(BUILD_DIR)/bin/structural_sim_beam_history: FORCE $(BEAM_INPUTS) src/beam_view/history.h
	$(MAKE) -C $(SHARED_ROOT)/core/core_structural BUILD_DIR=$(BEAM_CORE) CC='$(CC)' CFLAGS='$(CFLAGS)' build
	@mkdir -p $(BUILD_DIR)/bin
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) -Wno-deprecated-declarations $(BEAM_INPUTS) $(JSON_SOURCE) $(BEAM_CORE)/libcore_structural.a $(LDFLAGS) -o $@
	python3 -B tools/build_beam_identity.py --build-dir $(BUILD_DIR) --shared-root $(SHARED_ROOT)
