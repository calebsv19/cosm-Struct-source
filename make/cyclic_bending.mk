# Independent cyclic qualification; always choose a fresh task-owned output.
.PHONY: qualify-cyclic-bending
$(BUILD_DIR)/tests/cyclic_bending_probe: beam-history tests/cyclic_bending_probe.c src/plastic_frame/section.c
	@mkdir -p $(BUILD_DIR)/tests
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) -Wno-deprecated-declarations -c $(JSON_SOURCE) -o $(BUILD_DIR)/tests/cyclic_json.o
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) tests/cyclic_bending_probe.c src/plastic_frame/section.c $(BUILD_DIR)/tests/cyclic_json.o $(BEAM_CORE)/libcore_structural.a $(LDFLAGS) -o $@
qualify-cyclic-bending: $(BUILD_DIR)/tests/cyclic_bending_probe
	python3 -B tests/qualify_cyclic_bending.py --probe $(abspath $(BUILD_DIR))/tests/cyclic_bending_probe --output $(abspath $(BUILD_DIR))/cyclic-bending
