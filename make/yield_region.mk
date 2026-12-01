# Accuracy qualification uses a task-owned BUILD_DIR and existing core only.
.PHONY: qualify-yield-region
$(BUILD_DIR)/tests/yield_region_probe: beam-history tests/yield_region_probe.c src/plastic_frame/section.c
	@mkdir -p $(BUILD_DIR)/tests
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) -Wno-deprecated-declarations -c $(JSON_SOURCE) -o $(BUILD_DIR)/tests/yield_region_json.o
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) tests/yield_region_probe.c src/plastic_frame/section.c $(BUILD_DIR)/tests/yield_region_json.o $(BEAM_CORE)/libcore_structural.a $(LDFLAGS) -o $@
qualify-yield-region: $(BUILD_DIR)/tests/yield_region_probe
	python3 -B tests/qualify_yield_region.py --probe $(abspath $(BUILD_DIR))/tests/yield_region_probe --output $(abspath $(BUILD_DIR))/yield-region
