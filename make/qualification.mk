# SS6 entry only. External/continuum and final qualification remain separate gates.
SS6_ENTRY_OUTPUT ?= $(BUILD_DIR)/ss6-entry.json
.PHONY: baseline-ss6 test-ss6-entry
baseline-ss6: build
	python3 -B tools/ss6_baseline.py --binary $(abspath $(BINARY)) --output $(abspath $(SS6_ENTRY_OUTPUT))
test-ss6-entry: build
	python3 -B tests/test_ss6_entry.py --binary $(abspath $(BINARY))

# Optional pinned external references; never run implicitly by build/test/runtime.
SS6_QUALIFICATION_OUTPUT ?= $(BUILD_DIR)/ss6-planar
.PHONY: qualify-ss6-orthotropic qualify-ss6-assemblies
qualify-ss6-orthotropic: build
	@mkdir -p $(SS6_QUALIFICATION_OUTPUT)
	$(REFERENCE_PYTHON) -B tests/qualify_ss6_orthotropic.py --binary $(abspath $(BINARY)) --output $(abspath $(SS6_QUALIFICATION_OUTPUT))/orthotropic.json
qualify-ss6-assemblies: build
	@mkdir -p $(SS6_QUALIFICATION_OUTPUT)
	$(REFERENCE_PYTHON) -B tests/qualify_ss6_assemblies.py --binary $(abspath $(BINARY)) --output $(abspath $(SS6_QUALIFICATION_OUTPUT))/assemblies.json

.PHONY: qualify-ss6-limits qualify-ss6-resources
qualify-ss6-limits: build
	@mkdir -p $(SS6_QUALIFICATION_OUTPUT)
	python3 -B tests/qualify_ss6_limits.py --binary $(abspath $(BINARY)) --output $(abspath $(SS6_QUALIFICATION_OUTPUT))/limits.json
qualify-ss6-resources: build
	@mkdir -p $(SS6_QUALIFICATION_OUTPUT)
	python3 -B tests/qualify_ss6_resources.py --binary $(abspath $(BINARY)) --output $(abspath $(SS6_QUALIFICATION_OUTPUT))/resources.json

# SS7.1–3 foundation only; no transient stepping or panel/modal qualification.
SS7_FOUNDATION_OUTPUT ?= $(BUILD_DIR)/ss7-foundation.json
.PHONY: test-ss7-foundation
test-ss7-foundation: build
	python3 -B tests/test_ss7_foundation.py --binary $(abspath $(BINARY)) --output $(abspath $(SS7_FOUNDATION_OUTPUT))
