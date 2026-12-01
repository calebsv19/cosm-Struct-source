.PHONY: build all run run-headless run-headless-smoke clean identity FORCE
all build: $(BINARY) identity workbench-launchers
$(BINARY): FORCE $(SOURCES) $(HEADERS) VERSION $(SHARED_ROOT)/core/core_structural/VERSION Makefile $(wildcard make/*.mk) tools/build_identity.py
	@python3 -B tools/shared_inputs.py --shared $(SHARED_ROOT)
	@mkdir -p $(BUILD_DIR)/bin
	@if ! python3 -B tools/build_identity.py --mode current $(IDENTITY_ARGS); then \
	 python3 -B tools/build_identity.py --mode capture $(IDENTITY_ARGS) && \
	 python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) -Wno-deprecated-declarations -c $(JSON_SOURCE) -o $(JSON_OBJECT) && \
	 python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) $(filter-out $(JSON_SOURCE),$(SOURCES)) $(JSON_OBJECT) $(LDFLAGS) -o $@ && \
	 python3 -B tools/build_identity.py --mode finalize $(IDENTITY_ARGS); fi
FORCE:
identity: $(BINARY)
	python3 -B tools/build_identity.py --mode verify $(IDENTITY_ARGS)
run run-headless: build
	$(BINARY) capabilities
run-headless-smoke: build
	$(BINARY) --trace-lifecycle inspect examples/frame.json
	$(BINARY) validate examples/membrane_2d.json
	$(BINARY) inspect examples/plate_2d.json
	$(BINARY) solve-static examples/cantilever_nodal.json
	$(BINARY) solve-static examples/elastic_gravity_frame.json
	$(BINARY) solve-static examples/uniform_supported_span.json
	$(BINARY) mesh-inspect examples/membrane_tension.json
	$(BINARY) solve-static examples/membrane_two_panel.json
clean:
	@echo 'Use a fresh task-owned BUILD_DIR; retained outputs are never recursively cleaned.' >&2
	@exit 2

.PHONY: workbench-launchers
workbench-launchers: $(BINARY)
	python3 -B tools/build_workbench.py --build-dir $(BUILD_DIR)
