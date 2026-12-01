.PHONY: test test-cli test-session test-lifecycle test-headers test-sanitize test-provenance test-frame-checkpoint test-frame-response test-stdio test-membrane-response
test: test-session test-lifecycle test-headers test-cli test-provenance test-frame-checkpoint test-frame-response test-stdio test-membrane-response test-plate-response test-workbench test-cyclic-frame

.PHONY: test-cyclic-frame
test-cyclic-frame:
	python3 -B tests/test_cyclic_frame.py
$(BUILD_DIR)/tests/session_test: FORCE tests/session_test.c src/session/session.c $(CORE_SOURCES) $(HEADERS) Makefile $(wildcard make/*.mk)
	@mkdir -p $(BUILD_DIR)/tests
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) tests/session_test.c src/session/session.c $(CORE_SOURCES) $(LDFLAGS) -o $@
test-session: $(BUILD_DIR)/tests/session_test
	$(BUILD_DIR)/tests/session_test
$(BUILD_DIR)/tests/lifecycle_test: FORCE tests/lifecycle_test.c $(filter-out src/main.c,$(SOURCES)) $(HEADERS) Makefile $(wildcard make/*.mk)
	@mkdir -p $(BUILD_DIR)/tests
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) -Wno-deprecated-declarations -c $(JSON_SOURCE) -o $(JSON_OBJECT)
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) tests/lifecycle_test.c $(filter-out src/main.c $(JSON_SOURCE),$(SOURCES)) $(JSON_OBJECT) $(LDFLAGS) -o $@
test-lifecycle: $(BUILD_DIR)/tests/lifecycle_test
	$(BUILD_DIR)/tests/lifecycle_test
test-headers:
	printf '#include "core_structural_spatial_dynamic.h"\nint main(void) { return 0; }\n' | $(CC) $(CFLAGS) -I$(SHARED_ROOT)/core/core_structural/include -x c -fsyntax-only -
	printf '#include "core_structural_spatial_dynamic.h"\nint main() { return 0; }\n' | $(CC) -std=c++17 -Wall -Wextra -Werror -I$(SHARED_ROOT)/core/core_structural/include -x c++ -fsyntax-only -
	printf '#include "core_structural_spatial_frame.h"\nint main(void) { return 0; }\n' | $(CC) $(CFLAGS) -I$(SHARED_ROOT)/core/core_structural/include -x c -fsyntax-only -
	printf '#include "core_structural_spatial_frame.h"\nint main() { return 0; }\n' | $(CC) -std=c++17 -Wall -Wextra -Werror -I$(SHARED_ROOT)/core/core_structural/include -x c++ -fsyntax-only -
	printf '#include "core_structural_inspection.h"\n#include "core_structural_support_motion.h"\nint main(void) { return 0; }\n' | $(CC) $(CFLAGS) -I$(SHARED_ROOT)/core/core_structural/include -x c -fsyntax-only -
	printf '#include "core_structural_inspection.h"\n#include "core_structural_support_motion.h"\nint main() { return 0; }\n' | $(CC) -std=c++17 -Wall -Wextra -Werror -I$(SHARED_ROOT)/core/core_structural/include -x c++ -fsyntax-only -
	printf '#include "core_structural_transient.h"\nint main(void) { return 0; }\n' | $(CC) $(CFLAGS) -I$(SHARED_ROOT)/core/core_structural/include -x c -fsyntax-only -
	printf '#include "core_structural_transient.h"\nint main() { return 0; }\n' | $(CC) -std=c++17 -Wall -Wextra -Werror -I$(SHARED_ROOT)/core/core_structural/include -x c++ -fsyntax-only -
	printf '#include "core_structural_dynamic_system.h"\nint main(void) { return 0; }\n' | $(CC) $(CFLAGS) -I$(SHARED_ROOT)/core/core_structural/include -x c -fsyntax-only -
	printf '#include "core_structural_dynamic_system.h"\nint main() { return 0; }\n' | $(CC) -std=c++17 -Wall -Wextra -Werror -I$(SHARED_ROOT)/core/core_structural/include -x c++ -fsyntax-only -
	printf '#include "core_structural_dynamic.h"\nint main(void) { return 0; }\n' | $(CC) $(CFLAGS) -I$(SHARED_ROOT)/core/core_structural/include -x c -fsyntax-only -
	printf '#include "core_structural_dynamic.h"\nint main() { return 0; }\n' | $(CC) -std=c++17 -Wall -Wextra -Werror -I$(SHARED_ROOT)/core/core_structural/include -x c++ -fsyntax-only -
	printf '#include "core_structural_plate.h"\nint main(void) { return 0; }\n' | $(CC) $(CFLAGS) -I$(SHARED_ROOT)/core/core_structural/include -x c -fsyntax-only -
	printf '#include "core_structural_plate.h"\nint main() { return 0; }\n' | $(CC) -std=c++17 -Wall -Wextra -Werror -I$(SHARED_ROOT)/core/core_structural/include -x c++ -fsyntax-only -
	printf '#include "core_structural.h"\nint main(void) { return 0; }\n' | $(CC) $(CFLAGS) -I$(SHARED_ROOT)/core/core_structural/include -x c -fsyntax-only -
	printf '#include "core_structural.h"\nint main() { return 0; }\n' | $(CC) -std=c++17 -Wall -Wextra -Werror -I$(SHARED_ROOT)/core/core_structural/include -x c++ -fsyntax-only -
	printf '#include "structural_sim/app.h"\n#include "structural_sim/session.h"\nint main(void) { return 0; }\n' | $(CC) $(CPPFLAGS) $(CFLAGS) -x c -fsyntax-only -
test-cli: build
	python3 -B tests/test_cli.py --binary $(abspath $(BINARY))
test-provenance:
	python3 -B tests/test_provenance.py
test-frame-checkpoint: build
	python3 -B tests/test_frame_checkpoint.py --binary $(abspath $(BINARY))
test-sanitize:
	$(MAKE) BUILD_DIR=$(BUILD_DIR)/sanitize CFLAGS='-std=c11 -Wall -Wextra -Wpedantic -Werror -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer' LDFLAGS='-lm -fsanitize=address,undefined' test

test-frame-response: build
	python3 -B tests/test_frame_response.py --binary $(abspath $(BINARY))

test-stdio: build
	python3 -B tests/test_stdio.py --binary $(abspath $(BINARY))

# Optional, explicit validation-only oracle; never imported by build/test/runtime.
REFERENCE_PYTHON ?= python3
REFERENCE_OUTPUT ?= $(BUILD_DIR)/opensees-proof.json
.PHONY: qualify-opensees
qualify-opensees: build
	$(REFERENCE_PYTHON) -B tests/qualify_opensees.py --binary $(abspath $(BINARY)) --output $(abspath $(REFERENCE_OUTPUT))

.PHONY: test-membrane-response
test-membrane-response: build
	python3 -B tests/test_membrane_response.py --binary $(abspath $(BINARY))

# Optional complete SS2 qualification. Install pinned reference tools in a task-owned environment.
MEMBRANE_OUTPUT ?= $(BUILD_DIR)/ss2-qualification
.PHONY: qualify-membrane
qualify-membrane: build
	@mkdir -p $(MEMBRANE_OUTPUT)
	$(REFERENCE_PYTHON) -B tests/qualify_membrane_opensees.py --binary $(abspath $(BINARY)) --output $(abspath $(MEMBRANE_OUTPUT))/opensees.json
	$(REFERENCE_PYTHON) -B tests/qualify_membrane_continuum.py --binary $(abspath $(BINARY)) --output $(abspath $(MEMBRANE_OUTPUT))/continuum.json
	python3 -B tests/qualify_membrane_boundaries.py --binary $(abspath $(BINARY)) --output $(abspath $(MEMBRANE_OUTPUT))/boundaries.json

.PHONY: test-plate-response
test-plate-response: build
	python3 -B tests/test_plate_response.py --binary $(abspath $(BINARY))

# Optional SS3 final qualification; references are never runtime/build dependencies.
PLATE_OUTPUT ?= $(BUILD_DIR)/ss3-qualification
PLATE_BRIDGE_FLAGS := $(if $(filter Darwin,$(shell uname -s)),-dynamiclib,-shared)
.PHONY: qualify-plate
qualify-plate: build
	@mkdir -p $(PLATE_OUTPUT)
	$(MAKE) -C $(SHARED_ROOT)/core/core_structural BUILD_DIR=$(abspath $(PLATE_OUTPUT))/bridge-core CFLAGS='$(CFLAGS) -fPIC' build
	$(CC) $(CFLAGS) $(PLATE_BRIDGE_FLAGS) -I$(SHARED_ROOT)/core/core_structural/include -I$(SHARED_ROOT)/core/core_base/include $(SHARED_ROOT)/core/core_structural/tests/plate_qualification_bridge.c $(PLATE_OUTPUT)/bridge-core/libcore_structural.a -lm -o $(PLATE_OUTPUT)/plate_bridge.so
	$(REFERENCE_PYTHON) -B tests/qualify_plate_modes.py --bridge $(abspath $(PLATE_OUTPUT))/plate_bridge.so --output $(abspath $(PLATE_OUTPUT))/modes.json
	$(REFERENCE_PYTHON) -B tests/qualify_plate_opensees.py --binary $(abspath $(BINARY)) --output $(abspath $(PLATE_OUTPUT))/opensees.json
	$(REFERENCE_PYTHON) -B tests/qualify_plate_continuum.py --binary $(abspath $(BINARY)) --output $(abspath $(PLATE_OUTPUT))/continuum.json
	$(REFERENCE_PYTHON) -B tests/qualify_plate_behavior.py --binary $(abspath $(BINARY)) --output $(abspath $(PLATE_OUTPUT))/behavior.json

.PHONY: test-workbench
test-workbench: build
	python3 -B tests/test_workbench.py --binary $(abspath $(BINARY))

# Explicit SS7 checkpoint proof; output must be a fresh task-owned report path.
SS7_BASELINE_OUTPUT ?= $(BUILD_DIR)/ss7-baseline.json
.PHONY: test-ss7-baseline
test-ss7-baseline: build
	python3 -B tests/test_ss7_baseline.py --binary $(abspath $(BINARY)) --output $(abspath $(SS7_BASELINE_OUTPUT))

SS7_TRANSIENT_OUTPUT ?= $(BUILD_DIR)/ss7-transient
.PHONY: qualify-ss7-transient
qualify-ss7-transient: build
	$(REFERENCE_PYTHON) -B tests/qualify_ss7_transient.py --binary $(abspath $(BINARY)) --output $(abspath $(SS7_TRANSIENT_OUTPUT))

SS7_EXECUTION_OUTPUT ?= $(BUILD_DIR)/ss7-execution
SS7_EXCITATION_OUTPUT ?= $(BUILD_DIR)/ss7-excitation
.PHONY: qualify-ss7-execution qualify-ss7-excitation
qualify-ss7-execution: build
	python3 -B tests/qualify_ss7_execution.py --binary $(abspath $(BINARY)) --output $(abspath $(SS7_EXECUTION_OUTPUT))
qualify-ss7-excitation: build
	$(REFERENCE_PYTHON) -B tests/qualify_ss7_excitation.py --binary $(abspath $(BINARY)) --output $(abspath $(SS7_EXCITATION_OUTPUT))

SS8_ENTRY_OUTPUT ?= $(BUILD_DIR)/ss8-entry.json
.PHONY: test-ss8-entry
test-ss8-entry: build
	python3 -B tests/test_ss8_foundation.py --binary $(abspath $(BINARY)) --output $(abspath $(SS8_ENTRY_OUTPUT))

SS8_FRAME_OUTPUT ?= $(BUILD_DIR)/ss8-frame.json
.PHONY: test-ss8-frame qualify-ss8-frame
test-ss8-frame: build
	python3 -B tests/qualify_ss8_frame.py --binary $(abspath $(BINARY)) --output $(abspath $(SS8_FRAME_OUTPUT))
qualify-ss8-frame: build
	$(REFERENCE_PYTHON) -B tests/qualify_ss8_frame.py --binary $(abspath $(BINARY)) --output $(abspath $(SS8_FRAME_OUTPUT)) --opensees

SS8_SHELL_OUTPUT ?= $(BUILD_DIR)/ss8-shell.json
.PHONY: test-ss8-shell qualify-ss8-shell
test-ss8-shell: build
	$(REFERENCE_PYTHON) -B tests/qualify_ss8_shell.py --binary $(abspath $(BINARY)) --output $(abspath $(SS8_SHELL_OUTPUT))
qualify-ss8-shell: build
	$(REFERENCE_PYTHON) -B tests/qualify_ss8_shell.py --binary $(abspath $(BINARY)) --output $(abspath $(SS8_SHELL_OUTPUT)) --opensees

.PHONY: qualify-ss8-dynamics qualify-ss8-execution
qualify-ss8-dynamics: build
	$(REFERENCE_PYTHON) -B tests/test_ss8_spatial_dynamics.py --binary $(abspath $(BINARY)) --output $(abspath $(BUILD_DIR))/ss8-dynamics.json
qualify-ss8-execution: build
	python3 -B tests/qualify_ss7_execution.py --spatial --binary $(abspath $(BINARY)) --output $(abspath $(BUILD_DIR))/ss8-execution

# Qualification-only producer package wrapper; no sCulpt source mutation/build root.
SCULPT_SOURCE ?= $(abspath $(SHARED_ROOT)/../line_drawing)
$(BUILD_DIR)/tests/scene_fixture_publisher: FORCE tests/scene_fixture_publisher.c $(SOURCES) $(HEADERS)
	@mkdir -p $(BUILD_DIR)/tests
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) -Wno-deprecated-declarations -c $(JSON_SOURCE) -o $(JSON_OBJECT)
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) -I$(SCULPT_SOURCE)/src -I$(SCULPT_SOURCE)/external tests/scene_fixture_publisher.c $(SCULPT_SOURCE)/src/Core/sculpt_scene_package.c $(filter-out src/main.c $(JSON_SOURCE),$(SOURCES)) $(JSON_OBJECT) $(LDFLAGS) -o $@
.PHONY: scene-fixture-publisher
scene-fixture-publisher: $(BUILD_DIR)/tests/scene_fixture_publisher

.PHONY: test-beam-ui
test-beam-ui:
	python3 -B tools/qualify_beam_ui.py --build-dir $(abspath $(BUILD_DIR))/beam-ui-tests

.PHONY: test-beam-lab
test-beam-lab: gui-build
	python3 -B tools/qualify_beam_lab.py --build-dir $(abspath $(BUILD_DIR))/beam-lab-tests --core-archive $(abspath $(BUILD_DIR))/gui/numerical/libcore_structural.a

.PHONY: test-command-completion
$(BUILD_DIR)/tests/command_completion_test: FORCE tests/command_completion_test.c $(filter-out src/main.c,$(SOURCES)) $(HEADERS)
	@mkdir -p $(BUILD_DIR)/tests
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) -Wno-deprecated-declarations -c $(JSON_SOURCE) -o $(JSON_OBJECT)
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) tests/command_completion_test.c $(filter-out src/main.c $(JSON_SOURCE),$(SOURCES)) $(JSON_OBJECT) $(LDFLAGS) -o $@
test-command-completion: $(BUILD_DIR)/tests/command_completion_test
	$(BUILD_DIR)/tests/command_completion_test $(CURDIR)
