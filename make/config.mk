CC = /usr/bin/clang
BUILD_DIR ?= build
DEPS_DIR ?= $(BUILD_DIR)/dependencies
SHARED_ROOT ?= $(abspath $(DEPS_DIR))/shared
CFLAGS ?= -std=c11 -Wall -Wextra -Wpedantic -Werror -O2 -g
LDFLAGS ?= -lm
VERSION := $(shell cat VERSION)
CORE_VERSION := $(shell cat $(SHARED_ROOT)/core/core_structural/VERSION)
CPPFLAGS += -I$(SHARED_ROOT)/core/core_sim/include  -Iinclude -Isrc/app -I$(SHARED_ROOT)/core/core_structural/include \
 -I$(SHARED_ROOT)/core/core_base/include -I$(SHARED_ROOT)/core/core_io/include \
 -I$(SHARED_ROOT)/core/core_units/include -I$(SHARED_ROOT)/shape/external/cjson \
 -DSTRUCTURAL_SIM_VERSION=\"$(VERSION)\" -DCORE_STRUCTURAL_VERSION=\"$(CORE_VERSION)\"
APP_SOURCES := src/elastic_vibration/document.c src/elastic_vibration/run.c src/runtime/elastic_vibration_command.c  src/plastic_frame/stability_history.c src/plastic_frame/load_bounds.c src/plastic_frame/section.c src/plastic_frame/geometry.c  src/plastic_frame/progressive.c src/plastic_frame/progressive_result.c  src/plastic_frame/joint_failure.c  src/plastic_frame/joint_yielding.c  src/plastic_frame/joint_comparison.c  src/plastic_frame/motion.c  src/runtime/softening_beam_command.c src/softening_beam/document.c src/softening_beam/result.c src/runtime/softening_command.c src/scene_lab/limit_readout.c src/material_experiments/document.c src/material_experiments/assessment.c src/plastic_frame/stress.c src/plastic_frame/failure.c src/plastic_frame/document.c src/plastic_frame/result.c  src/materials/profile.c src/materials/beam_document.c src/materials/beam_run.c src/document/experiment_read.c  src/scene_lab/assessment.c src/scene_lab/assessment_frame.c src/scene_lab/assessment_surface.c  src/scene_lab/vibration.c src/scene_lab/vibration_result.c src/scene_lab/surface.c src/scene_lab/surface_result.c src/runtime/experiment_command.c src/scene_lab/scene.c src/scene_lab/result.c src/document/model_json.c \
  src/runtime/thermal_input.c src/runtime/scene_bundle_command.c \
  src/runtime/spatial_dynamic_output.c \
  src/runtime/spatial_shell_output.c  src/runtime/spatial_solve_output.c  src/document/spatial_document.c src/runtime/spatial_commands.c \
  src/main.c src/app/app_main.c src/app/app_lifecycle.c \
 src/runtime/headless_runtime.c src/runtime/frame_output.c src/runtime/membrane_output.c src/runtime/plate_output.c src/runtime/command_schema.c src/runtime/command_dispatch.c \
 src/runtime/frame_operators_output.c src/runtime/dynamic_baseline_output.c src/runtime/dynamic_history_input.c src/runtime/transient_probe_output.c src/runtime/dynamic_session_commands.c src/runtime/dynamic_time_adapter.c src/runtime/dynamic_state_codec.c src/runtime/dynamic_inspection_output.c src/runtime/stdio_transport.c src/runtime/mcp_transport.c src/document/path_admission.c src/session/session.c src/document/document.c \
 src/document/json_inertia.c src/document/json_fields.c src/document/json_lexical.c src/document/json_records.c src/document/json_membrane.c
CORE_SOURCES := $(SHARED_ROOT)/core/core_structural/src/core_structural_section_recovery.c $(SHARED_ROOT)/core/core_structural/src/core_structural_section_inertia.c $(SHARED_ROOT)/core/core_structural/src/core_structural_frame_vibration.c $(SHARED_ROOT)/core/core_structural/src/core_structural_corotational.c $(SHARED_ROOT)/core/core_structural/src/core_structural_frame_stability.c  $(SHARED_ROOT)/core/core_structural/src/core_structural_progressive_frame.c $(SHARED_ROOT)/core/core_structural/src/core_structural_progressive_frame_events.c  $(SHARED_ROOT)/core/core_structural/src/core_structural_joint_failure.c $(SHARED_ROOT)/core/core_structural/src/core_structural_joint_failure_locator.c  $(SHARED_ROOT)/core/core_structural/src/core_structural_plastic_frame_joints.c $(SHARED_ROOT)/core/core_structural/src/core_structural_plastic_frame_clone.c  $(SHARED_ROOT)/core/core_structural/src/core_structural_frame_motion.c $(SHARED_ROOT)/core/core_structural/src/core_structural_frame_motion_integrate.c  $(SHARED_ROOT)/core/core_structural/src/core_structural_redundant_frame_locator.c $(SHARED_ROOT)/core/core_structural/src/core_structural_redundant_frame.c $(SHARED_ROOT)/core/core_structural/src/core_structural_softening_beam_separation.c $(SHARED_ROOT)/core/core_structural/src/core_structural_softening_beam.c $(SHARED_ROOT)/core/core_structural/src/core_structural_softening.c $(SHARED_ROOT)/core/core_structural/src/core_structural_softening_state.c $(SHARED_ROOT)/core/core_structural/src/core_structural_damage_onset.c $(SHARED_ROOT)/core/core_structural/src/core_structural_plastic_frame.c $(SHARED_ROOT)/core/core_structural/src/core_structural_plastic_frame_element.c  $(SHARED_ROOT)/core/core_structural/src/core_structural_fiber_thermal.c $(SHARED_ROOT)/core/core_structural/src/core_structural_fiber_beam.c $(SHARED_ROOT)/core/core_structural/src/core_structural_fiber_beam_element.c $(SHARED_ROOT)/core/core_structural/src/core_structural_fiber_beam_solve.c $(SHARED_ROOT)/core/core_structural/src/core_structural_uniaxial.c $(SHARED_ROOT)/core/core_structural/src/core_structural_uniaxial_state.c  $(SHARED_ROOT)/core/core_structural/src/core_structural_thermal_strain.c $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_inertia.c $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_condense.c $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_dynamic.c $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_transient.c \
  $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_shell_element.c $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_shell_validate.c $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_shell_assemble.c $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_shell_recovery.c \
  $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_frame_owner.c $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_frame_element.c $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_frame_assemble.c $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_frame_linear.c $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_frame_constraints.c $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_frame_validate.c $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_frame_recovery.c \
  $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_basis.c $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_validate.c $(SHARED_ROOT)/core/core_structural/src/core_structural_spatial_compile.c \
  $(SHARED_ROOT)/core/core_structural/src/core_structural_model.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_validate.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_analysis.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_frame_element.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_frame_compile.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_frame_assemble.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_frame_linear.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_frame_connections.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_dynamic_compile.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_dynamic_assemble.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_axial_inertia.c $(SHARED_ROOT)/core/core_structural/src/core_structural_frame_inertia.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_dynamic_operators.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_dynamic_skyline.c $(SHARED_ROOT)/core/core_structural/src/core_structural_dynamic_system.c $(SHARED_ROOT)/core/core_structural/src/core_structural_dynamic_panel.c $(SHARED_ROOT)/core/core_structural/src/core_structural_dynamic_modes.c $(SHARED_ROOT)/core/core_structural/src/core_structural_dynamic_damping.c $(SHARED_ROOT)/core/core_structural/src/core_structural_dynamic_history.c $(SHARED_ROOT)/core/core_structural/src/core_structural_dynamic_initial.c $(SHARED_ROOT)/core/core_structural/src/core_structural_transient_forcing.c $(SHARED_ROOT)/core/core_structural/src/core_structural_transient.c $(SHARED_ROOT)/core/core_structural/src/core_structural_transient_forces.c $(SHARED_ROOT)/core/core_structural/src/core_structural_transient_fields.c $(SHARED_ROOT)/core/core_structural/src/core_structural_support_motion.c $(SHARED_ROOT)/core/core_structural/src/core_structural_support_patterns.c $(SHARED_ROOT)/core/core_structural/src/core_structural_support_energy.c $(SHARED_ROOT)/core/core_structural/src/core_structural_transient_restore.c $(SHARED_ROOT)/core/core_structural/src/core_structural_inspection.c $(SHARED_ROOT)/core/core_structural/src/core_structural_inspection_frame.c $(SHARED_ROOT)/core/core_structural/src/core_structural_inspection_panel.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_frame_loads.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_frame_recovery.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_frame_result.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_membrane_constraints.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_membrane_element.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_membrane_linear.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_membrane_loads.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_membrane_material.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_membrane_mesh.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_membrane_recovery.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_membrane_reduce.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_membrane_run.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_membrane_validate.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_plate_element.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_plate_constraints.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_plate_loads.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_plate_recovery.c \
 $(SHARED_ROOT)/core/core_structural/src/core_structural_plate_run.c \
 $(SHARED_ROOT)/core/core_base/src/core_base.c $(SHARED_ROOT)/core/core_units/src/core_units.c
JSON_SOURCE := $(SHARED_ROOT)/shape/external/cjson/cJSON.c
JSON_OBJECT := $(BUILD_DIR)/cJSON.o
SOURCES := $(APP_SOURCES) $(CORE_SOURCES) $(SHARED_ROOT)/core/core_sim/src/core_sim.c $(SHARED_ROOT)/core/core_sim/src/core_sim_time.c $(JSON_SOURCE)
HEADERS := $(SHARED_ROOT)/core/core_sim/include/core_sim.h $(SHARED_ROOT)/core/core_sim/include/core_sim_time.h $(SHARED_ROOT)/core/core_sim/VERSION  $(wildcard include/structural_sim/*.h src/app/*.h src/document/*.h src/runtime/*.h src/scene_lab/*.h src/materials/*.h src/plastic_frame/*.h src/material_experiments/*.h src/softening_beam/*.h) \
 $(wildcard $(SHARED_ROOT)/core/core_structural/include/*.h $(SHARED_ROOT)/core/core_structural/src/*.h) \
 $(SHARED_ROOT)/core/core_base/include/core_base.h $(SHARED_ROOT)/core/core_units/include/core_units.h \
 $(SHARED_ROOT)/core/core_io/include/core_io.h $(SHARED_ROOT)/shape/external/cjson/cJSON.h
BINARY := $(BUILD_DIR)/bin/structural_sim
IDENTITY_ARGS = --output $(BUILD_DIR)/build_identity.json --binary $(BINARY) --compiler $(CC) --flags '$(CPPFLAGS) $(CFLAGS) $(LDFLAGS); cJSON-only: -Wno-deprecated-declarations' --dependencies $(BINARY).inputs.json --dependencies $(JSON_OBJECT).inputs.json --inputs $(SOURCES) $(HEADERS) VERSION $(SHARED_ROOT)/core/core_structural/VERSION Makefile $(wildcard make/*.mk) tools/build_identity.py tools/compiler_identity.py tools/host_compile.py tools/shared_compile.py tools/shared_inputs.py config/shared_adoption.json

WORKBENCH_INPUTS := $(wildcard tools/cyclic_frame/*.py tools/brace_gravity/*.py tools/confidence/*.py) tools/distributed_braces.py tools/slack_braces.py tools/slack_braces_diagnostics.py tools/axial_brace_inertia.py tools/loaded_braced_assembly.py tools/braced_frame_connections.py tools/braced_frame_assembly.py tools/frame_record_chunks.py tools/elastic_vibration.py  $(wildcard tools/ss4/*.py tools/ss7/*.py tools/ss8/*.py tools/ss9/*.py) tools/structural_workbench.py tools/structural_worker.py tools/structural_reader.py tools/spatial_viewer.py tools/thermal_history_example.py tools/build_workbench.py
IDENTITY_ARGS += $(WORKBENCH_INPUTS)

# SS8.13 adopts unchanged package verification; no producer or shared source edit.
CPPFLAGS += -I$(SHARED_ROOT)/core/core_scene_compile/include -I$(SHARED_ROOT)/core/core_scene/include -I$(SHARED_ROOT)/core/core_object/include -I$(SHARED_ROOT)/core/core_io/include
SCENE_SOURCES := $(SHARED_ROOT)/core/core_scene_compile/src/core_scene_compile.c $(SHARED_ROOT)/core/core_scene_compile/src/core_scene_compile_digest.c $(SHARED_ROOT)/core/core_scene_compile/src/core_scene_compile_dependencies.c $(SHARED_ROOT)/core/core_scene_compile/src/core_scene_compile_bundle.c $(SHARED_ROOT)/core/core_scene_compile/src/core_scene_compile_payload.c $(SHARED_ROOT)/core/core_scene_compile/src/core_scene_compile_verify.c $(SHARED_ROOT)/core/core_scene/src/core_scene.c $(SHARED_ROOT)/core/core_object/src/core_object.c $(SHARED_ROOT)/core/core_io/src/core_io.c
SOURCES += $(SCENE_SOURCES)
HEADERS += $(foreach lib,core_scene_compile core_scene core_object core_io,$(wildcard $(SHARED_ROOT)/core/$(lib)/include/*.h))

HEADERS += $(foreach module,core_scene_compile core_scene core_object core_io,$(SHARED_ROOT)/core/$(module)/VERSION)

# Scene verifier private headers are linked inputs too.
HEADERS += $(foreach module,core_scene_compile core_scene core_object core_io,$(wildcard $(SHARED_ROOT)/core/$(module)/src/*.h))

HEADERS += $(wildcard src/elastic_vibration/*.h)
