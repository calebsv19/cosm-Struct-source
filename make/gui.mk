GUI_BUILD_DIR ?= $(abspath $(BUILD_DIR))/gui
GUI_INPUTS ?= $(abspath $(DEPS_DIR))/gui-inputs
GUI_STATE_DIR ?= $(abspath $(BUILD_DIR))/viewer-state

.PHONY: gui-build gui-run
gui-build: build
	python3 -B tools/build_gui.py --build-dir "$(abspath $(GUI_BUILD_DIR))" \
	  --native "$(abspath $(BINARY))" --shared-root "$(abspath $(SHARED_ROOT))" \
	  --gui-inputs "$(abspath $(GUI_INPUTS))" --state-root "$(abspath $(GUI_STATE_DIR))"

gui-run: gui-build
	VK_RENDERER_SHADER_ROOT="$(abspath $(GUI_BUILD_DIR))/accepted-gui-inputs/vk_renderer" \
	  "$(abspath $(GUI_BUILD_DIR))/structural_sim_gui"
