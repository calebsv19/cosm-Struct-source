.PHONY: test-mounting
test: test-mounting
test-mounting: build
	python3 -B tests/test_mounting_assembly.py --binary $(abspath $(BINARY))
	python3 -B tests/test_mounting_layers.py --binary $(abspath $(BINARY))

.PHONY: test-cabinet-joints
test: test-cabinet-joints
test-cabinet-joints: build
	python3 -B tests/test_cabinet_joints.py --binary $(abspath $(BINARY))

.PHONY: test-drawer-support
test: test-drawer-support
test-drawer-support: build
	python3 -B tests/test_drawer_support.py --binary $(abspath $(BINARY))

.PHONY: test-drawer-vibration
test: test-drawer-vibration
test-drawer-vibration: build
	python3 -B tests/test_drawer_vibration.py --binary $(abspath $(BINARY))

.PHONY: test-design-comparison
test: test-design-comparison
test-design-comparison: build
	python3 -B tests/test_design_comparison.py --binary $(abspath $(BINARY))
