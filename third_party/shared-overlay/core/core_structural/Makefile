CC = /usr/bin/clang
AR = ar
BUILD_DIR ?= build
BASE_ROOT ?= ../core_base
CFLAGS ?= -std=c11 -Wall -Wextra -Wpedantic -Werror -O2 -g
CPPFLAGS += -Iinclude -I$(BASE_ROOT)/include -DCORE_STRUCTURAL_VERSION=\"$(shell cat VERSION)\"
SOURCES := src/core_structural_contact.c src/core_structural_nonlinear_frame_events.c src/core_structural_section_recovery.c src/core_structural_section_inertia.c src/core_structural_nonlinear_frame_accuracy.c src/core_structural_nonlinear_frame_rk5.c src/core_structural_nonlinear_frame_substep.c src/core_structural_nonlinear_frame_braces.c src/core_structural_brace.c src/core_structural_nonlinear_frame.c src/core_structural_nonlinear_frame_step.c src/core_structural_nonlinear_frame_fields.c src/core_structural_loaded_frame.c src/core_structural_loaded_frame_element.c src/core_structural_loaded_frame_solve.c src/core_structural_distributed_equilibrium.c src/core_structural_brace_stability.c src/core_structural_frame_vibration.c src/core_structural_corotational.c src/core_structural_frame_stability.c  src/core_structural_progressive_frame.c src/core_structural_progressive_frame_events.c  src/core_structural_joint_failure.c src/core_structural_joint_failure_locator.c  src/core_structural_plastic_frame_joints.c src/core_structural_plastic_frame_clone.c  src/core_structural_frame_motion.c src/core_structural_frame_motion_integrate.c  src/core_structural_redundant_frame_locator.c src/core_structural_redundant_frame.c src/core_structural_softening_beam_separation.c src/core_structural_softening_beam.c src/core_structural_softening.c src/core_structural_softening_state.c src/core_structural_damage_onset.c src/core_structural_plastic_frame.c src/core_structural_plastic_frame_element.c  src/core_structural_fiber_thermal.c src/core_structural_fiber_beam.c src/core_structural_fiber_beam_element.c src/core_structural_fiber_beam_solve.c src/core_structural_axial.c src/core_structural_axial_solve.c src/core_structural_uniaxial.c src/core_structural_uniaxial_state.c src/core_structural_thermal_strain.c src/core_structural_spatial_inertia.c src/core_structural_spatial_condense.c src/core_structural_spatial_dynamic.c src/core_structural_spatial_transient.c \
  src/core_structural_spatial_shell_element.c src/core_structural_spatial_shell_validate.c src/core_structural_spatial_shell_assemble.c src/core_structural_spatial_shell_recovery.c \
  src/core_structural_spatial_frame_owner.c src/core_structural_spatial_frame_element.c src/core_structural_spatial_frame_assemble.c src/core_structural_spatial_frame_linear.c src/core_structural_spatial_frame_constraints.c src/core_structural_spatial_frame_validate.c src/core_structural_spatial_frame_recovery.c \
  src/core_structural_spatial_basis.c src/core_structural_spatial_validate.c src/core_structural_spatial_compile.c \
  src/core_structural_model.c src/core_structural_validate.c src/core_structural_analysis.c \
 src/core_structural_frame_element.c src/core_structural_frame_compile.c \
 src/core_structural_frame_assemble.c src/core_structural_frame_linear.c \
 src/core_structural_frame_connections.c \
 src/core_structural_dynamic_compile.c src/core_structural_dynamic_assemble.c \
 src/core_structural_axial_inertia.c src/core_structural_frame_inertia.c src/core_structural_dynamic_operators.c \
 src/core_structural_dynamic_skyline.c src/core_structural_dynamic_system.c src/core_structural_dynamic_panel.c src/core_structural_dynamic_modes.c src/core_structural_dynamic_damping.c src/core_structural_dynamic_history.c src/core_structural_dynamic_initial.c src/core_structural_transient.c src/core_structural_transient_forcing.c src/core_structural_transient_forces.c src/core_structural_transient_fields.c src/core_structural_support_motion.c src/core_structural_support_patterns.c src/core_structural_support_energy.c src/core_structural_transient_restore.c src/core_structural_inspection.c src/core_structural_inspection_frame.c src/core_structural_inspection_panel.c \
 src/core_structural_frame_loads.c \
 src/core_structural_frame_recovery.c \
 src/core_structural_frame_result.c \
 src/core_structural_membrane_constraints.c \
 src/core_structural_membrane_element.c \
 src/core_structural_membrane_linear.c \
 src/core_structural_membrane_loads.c \
 src/core_structural_membrane_material.c \
 src/core_structural_membrane_mesh.c \
 src/core_structural_membrane_recovery.c \
 src/core_structural_membrane_reduce.c \
 src/core_structural_membrane_run.c \
 src/core_structural_membrane_validate.c src/core_structural_plate_element.c src/core_structural_plate_constraints.c src/core_structural_plate_loads.c src/core_structural_plate_recovery.c src/core_structural_plate_run.c $(BASE_ROOT)/src/core_base.c
OBJECTS := $(addprefix $(BUILD_DIR)/,$(notdir $(SOURCES:.c=.o)))
.PHONY: all build test test-model test-frame clean FORCE
all build: $(BUILD_DIR)/libcore_structural.a
$(BUILD_DIR)/%.o: src/%.c VERSION Makefile FORCE
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c $< -o $@
$(BUILD_DIR)/core_base.o: $(BASE_ROOT)/src/core_base.c Makefile FORCE
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c $< -o $@
$(BUILD_DIR)/libcore_structural.a: $(OBJECTS)
	$(AR) rcs $@ $^
$(BUILD_DIR)/core_structural_test: tests/core_structural_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
$(BUILD_DIR)/core_structural_frame_test: tests/core_structural_frame_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
test: test-model test-frame test-membrane test-plate
test-model: $(BUILD_DIR)/core_structural_test
	$(BUILD_DIR)/core_structural_test
test-frame: $(BUILD_DIR)/core_structural_frame_test
	$(BUILD_DIR)/core_structural_frame_test
clean:
	@echo 'Use a fresh task-owned BUILD_DIR; retained outputs are never recursively cleaned.' >&2
	@exit 2
FORCE:
-include $(OBJECTS:.o=.d)

$(BUILD_DIR)/core_structural_membrane_test: tests/core_structural_membrane_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_membrane.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-membrane
test-membrane: $(BUILD_DIR)/core_structural_membrane_test
	$(BUILD_DIR)/core_structural_membrane_test

$(BUILD_DIR)/core_structural_plate_test: tests/core_structural_plate_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_plate.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-plate
test-plate: $(BUILD_DIR)/core_structural_plate_test
	$(BUILD_DIR)/core_structural_plate_test

$(BUILD_DIR)/core_structural_dynamic_test: tests/core_structural_dynamic_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_dynamic.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-dynamic-foundation
test-dynamic-foundation: $(BUILD_DIR)/core_structural_dynamic_test
	$(BUILD_DIR)/core_structural_dynamic_test
test: test-dynamic-foundation

$(BUILD_DIR)/core_structural_dynamic_system_test: tests/core_structural_dynamic_system_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_dynamic_system.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-dynamic-baseline
test-dynamic-baseline: $(BUILD_DIR)/core_structural_dynamic_system_test
	$(BUILD_DIR)/core_structural_dynamic_system_test
test: test-dynamic-baseline

$(BUILD_DIR)/core_structural_transient_test: tests/core_structural_transient_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_transient.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-transient
test-transient: $(BUILD_DIR)/core_structural_transient_test
	$(BUILD_DIR)/core_structural_transient_test
test: test-transient

$(BUILD_DIR)/core_structural_support_test: tests/core_structural_support_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_support_motion.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-support
test-support: $(BUILD_DIR)/core_structural_support_test
	$(BUILD_DIR)/core_structural_support_test
test: test-support

$(BUILD_DIR)/core_structural_spatial_test: tests/core_structural_spatial_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_spatial.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-spatial-foundation
test-spatial-foundation: $(BUILD_DIR)/core_structural_spatial_test
	$(BUILD_DIR)/core_structural_spatial_test
test: test-spatial-foundation

$(BUILD_DIR)/core_structural_spatial_frame_test: tests/core_structural_spatial_frame_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_spatial_frame.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-spatial-frame
test-spatial-frame: $(BUILD_DIR)/core_structural_spatial_frame_test
	$(BUILD_DIR)/core_structural_spatial_frame_test
test: test-spatial-frame

$(BUILD_DIR)/core_structural_spatial_shell_test: tests/core_structural_spatial_shell_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_spatial_shell.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-spatial-shell
test-spatial-shell: $(BUILD_DIR)/core_structural_spatial_shell_test
	$(BUILD_DIR)/core_structural_spatial_shell_test
test: test-spatial-shell

$(BUILD_DIR)/core_structural_spatial_dynamic_test: tests/core_structural_spatial_dynamic_test.c $(BUILD_DIR)/libcore_structural.a Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-spatial-dynamic
test-spatial-dynamic: $(BUILD_DIR)/core_structural_spatial_dynamic_test
	$(BUILD_DIR)/core_structural_spatial_dynamic_test
test: test-spatial-dynamic

$(BUILD_DIR)/core_structural_thermal_strain_test: tests/core_structural_thermal_strain_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_thermal_strain.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-thermal-strain
test-thermal-strain: $(BUILD_DIR)/core_structural_thermal_strain_test
	$(BUILD_DIR)/core_structural_thermal_strain_test
test: test-thermal-strain

$(BUILD_DIR)/core_structural_spatial_capacity_test: tests/core_structural_spatial_capacity_test.c $(BUILD_DIR)/libcore_structural.a Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-spatial-capacity
test-spatial-capacity: $(BUILD_DIR)/core_structural_spatial_capacity_test
	$(BUILD_DIR)/core_structural_spatial_capacity_test
test: test-spatial-capacity

$(BUILD_DIR)/core_structural_uniaxial_test: tests/core_structural_uniaxial_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_uniaxial.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-uniaxial
test-uniaxial: $(BUILD_DIR)/core_structural_uniaxial_test
	$(BUILD_DIR)/core_structural_uniaxial_test
test: test-uniaxial

$(BUILD_DIR)/core_structural_axial_test: tests/core_structural_axial_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_axial.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-axial
test-axial: $(BUILD_DIR)/core_structural_axial_test
	$(BUILD_DIR)/core_structural_axial_test
test: test-axial

$(BUILD_DIR)/core_structural_fiber_beam_test: tests/core_structural_fiber_beam_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_fiber_beam.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-fiber-beam
test-fiber-beam: $(BUILD_DIR)/core_structural_fiber_beam_test
	$(BUILD_DIR)/core_structural_fiber_beam_test
test: test-fiber-beam

$(BUILD_DIR)/core_structural_fiber_thermal_test: tests/core_structural_fiber_thermal_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_fiber_thermal.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-fiber-thermal
test-fiber-thermal: $(BUILD_DIR)/core_structural_fiber_thermal_test
	$(BUILD_DIR)/core_structural_fiber_thermal_test
test: test-fiber-thermal

$(BUILD_DIR)/core_structural_plastic_frame_test: tests/core_structural_plastic_frame_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_plastic_frame.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a $(LDFLAGS) -o $@
.PHONY: test-plastic-frame
test-plastic-frame: $(BUILD_DIR)/core_structural_plastic_frame_test
	$(BUILD_DIR)/core_structural_plastic_frame_test
test: test-plastic-frame

$(BUILD_DIR)/core_structural_damage_onset_test: tests/core_structural_damage_onset_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_damage_onset.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-damage-onset
test-damage-onset: $(BUILD_DIR)/core_structural_damage_onset_test
	$(BUILD_DIR)/core_structural_damage_onset_test
test: test-damage-onset

$(BUILD_DIR)/core_structural_softening_test: tests/core_structural_softening_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_softening.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-softening
test-softening: $(BUILD_DIR)/core_structural_softening_test
	$(BUILD_DIR)/core_structural_softening_test
test: test-softening

$(BUILD_DIR)/core_structural_softening_beam_test: tests/core_structural_softening_beam_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_softening_beam.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-softening-beam
test-softening-beam: $(BUILD_DIR)/core_structural_softening_beam_test
	$(BUILD_DIR)/core_structural_softening_beam_test
test: test-softening-beam

$(BUILD_DIR)/core_structural_beam_separation_test: tests/core_structural_beam_separation_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_softening_beam.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
test-separation: $(BUILD_DIR)/core_structural_beam_separation_test
	$(BUILD_DIR)/core_structural_beam_separation_test
test: test-separation

$(BUILD_DIR)/core_structural_redundant_frame_test: tests/core_structural_redundant_frame_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_redundant_frame.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
test-redundant-frame: $(BUILD_DIR)/core_structural_redundant_frame_test
	$(BUILD_DIR)/core_structural_redundant_frame_test
test: test-redundant-frame

$(BUILD_DIR)/core_structural_strain_failure_test: tests/core_structural_strain_failure_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_redundant_frame.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
test-strain-failure: $(BUILD_DIR)/core_structural_strain_failure_test
	$(BUILD_DIR)/core_structural_strain_failure_test
test: test-strain-failure

$(BUILD_DIR)/core_structural_frame_motion_test: tests/core_structural_frame_motion_test.c $(BUILD_DIR)/libcore_structural.a Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
test-motion: $(BUILD_DIR)/core_structural_frame_motion_test
	$(BUILD_DIR)/core_structural_frame_motion_test
test: test-motion

$(BUILD_DIR)/core_structural_joint_test: tests/core_structural_joint_test.c $(BUILD_DIR)/libcore_structural.a Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
test-joints: $(BUILD_DIR)/core_structural_joint_test
	$(BUILD_DIR)/core_structural_joint_test
test: test-joints

$(BUILD_DIR)/core_structural_joint_yield_test: tests/core_structural_joint_yield_test.c $(BUILD_DIR)/libcore_structural.a
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@

test-joint-yield: $(BUILD_DIR)/core_structural_joint_yield_test
	$(BUILD_DIR)/core_structural_joint_yield_test

test: test-joint-yield

$(BUILD_DIR)/core_structural_joint_failure_test: tests/core_structural_joint_failure_test.c $(BUILD_DIR)/libcore_structural.a
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@

test-joint-failure: $(BUILD_DIR)/core_structural_joint_failure_test
	$(BUILD_DIR)/core_structural_joint_failure_test

test: test-joint-failure

$(BUILD_DIR)/core_structural_progressive_frame_test: tests/core_structural_progressive_frame_test.c $(BUILD_DIR)/libcore_structural.a
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@

test-progressive: $(BUILD_DIR)/core_structural_progressive_frame_test
	$(BUILD_DIR)/core_structural_progressive_frame_test

test: test-progressive

$(BUILD_DIR)/core_structural_corotational_test: tests/core_structural_corotational_test.c $(BUILD_DIR)/libcore_structural.a
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-corotational
test-corotational: $(BUILD_DIR)/core_structural_corotational_test
	$(BUILD_DIR)/core_structural_corotational_test
test: test-corotational

$(BUILD_DIR)/core_structural_convergence_test: tests/core_structural_convergence_test.c $(BUILD_DIR)/libcore_structural.a
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-convergence
test-convergence: $(BUILD_DIR)/core_structural_convergence_test
	$(BUILD_DIR)/core_structural_convergence_test
test: test-convergence

$(BUILD_DIR)/core_structural_frame_vibration_test: tests/core_structural_frame_vibration_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_frame_motion.h
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-vibration
test-vibration: $(BUILD_DIR)/core_structural_frame_vibration_test
	$(BUILD_DIR)/core_structural_frame_vibration_test
test: test-vibration

$(BUILD_DIR)/core_structural_preloaded_vibration_test: tests/core_structural_preloaded_vibration_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_frame_motion.h
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-preloaded-vibration
test-preloaded-vibration: $(BUILD_DIR)/core_structural_preloaded_vibration_test
	$(BUILD_DIR)/core_structural_preloaded_vibration_test
test: test-preloaded-vibration

$(BUILD_DIR)/core_structural_forced_vibration_test: tests/core_structural_forced_vibration_test.c tests/core_structural_preloaded_vibration_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_frame_motion.h
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-forced-vibration
test-forced-vibration: $(BUILD_DIR)/core_structural_forced_vibration_test
	$(BUILD_DIR)/core_structural_forced_vibration_test
test: test-forced-vibration

.PHONY: test-loaded-frame
test: test-loaded-frame
$(BUILD_DIR)/core_structural_loaded_frame_test: tests/core_structural_loaded_frame_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_loaded_frame.h
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
test-loaded-frame: $(BUILD_DIR)/core_structural_loaded_frame_test
	$(BUILD_DIR)/core_structural_loaded_frame_test

.PHONY: test-nonlinear-frame
test: test-nonlinear-frame
test-nonlinear-frame: $(BUILD_DIR)/core_structural_nonlinear_frame_test
	$(BUILD_DIR)/core_structural_nonlinear_frame_test
$(BUILD_DIR)/core_structural_nonlinear_frame_test: tests/core_structural_nonlinear_frame_test.c $(BUILD_DIR)/libcore_structural.a Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@

.PHONY: test-brace
test: test-brace
test-brace: $(BUILD_DIR)/core_structural_brace_test
	$(BUILD_DIR)/core_structural_brace_test
$(BUILD_DIR)/core_structural_brace_test: tests/core_structural_brace_test.c $(BUILD_DIR)/libcore_structural.a Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@

$(BUILD_DIR)/core_structural_axial_inertia_test: tests/core_structural_axial_inertia_test.c $(BUILD_DIR)/libcore_structural.a include/core_structural_dynamic.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-axial-inertia
test-axial-inertia: $(BUILD_DIR)/core_structural_axial_inertia_test
	$(BUILD_DIR)/core_structural_axial_inertia_test
test: test-axial-inertia

$(BUILD_DIR)/core_structural_section_recovery_test: tests/core_structural_section_recovery_test.c $(BUILD_DIR)/libcore_structural.a Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-section-recovery
test-section-recovery: $(BUILD_DIR)/core_structural_section_recovery_test
	$(BUILD_DIR)/core_structural_section_recovery_test
test: test-section-recovery

$(BUILD_DIR)/core_structural_distributed_brace_test: tests/core_structural_distributed_brace_test.c $(BUILD_DIR)/libcore_structural.a Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
test-distributed-brace: $(BUILD_DIR)/core_structural_distributed_brace_test
	$(BUILD_DIR)/core_structural_distributed_brace_test
test: test-distributed-brace

$(BUILD_DIR)/core_structural_skyline_test: tests/core_structural_skyline_test.c $(BUILD_DIR)/libcore_structural.a Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
test-skyline: $(BUILD_DIR)/core_structural_skyline_test
	$(BUILD_DIR)/core_structural_skyline_test
test: test-skyline

$(BUILD_DIR)/core_structural_nonlinear_accuracy_test: tests/core_structural_nonlinear_accuracy_test.c $(BUILD_DIR)/libcore_structural.a Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-nonlinear-accuracy
test-nonlinear-accuracy: $(BUILD_DIR)/core_structural_nonlinear_accuracy_test
	$(BUILD_DIR)/core_structural_nonlinear_accuracy_test
test: test-nonlinear-accuracy

$(BUILD_DIR)/core_structural_switch_accuracy_test: tests/core_structural_switch_accuracy_test.c $(BUILD_DIR)/libcore_structural.a Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-switch-accuracy
test-switch-accuracy: $(BUILD_DIR)/core_structural_switch_accuracy_test
	$(BUILD_DIR)/core_structural_switch_accuracy_test
test: test-switch-accuracy

$(BUILD_DIR)/core_structural_high_frequency_accuracy_test: tests/core_structural_nonlinear_accuracy_test.c $(BUILD_DIR)/libcore_structural.a Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) -DCS_ACCURACY_HIGH_FREQUENCY=1 $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-high-frequency-accuracy
test-high-frequency-accuracy: $(BUILD_DIR)/core_structural_high_frequency_accuracy_test
	$(BUILD_DIR)/core_structural_high_frequency_accuracy_test
test: test-high-frequency-accuracy

$(BUILD_DIR)/core_structural_rk5_phase_test: tests/core_structural_nonlinear_accuracy_test.c $(BUILD_DIR)/libcore_structural.a Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) -DCS_ACCURACY_HIGH_FREQUENCY=1 -DCS_ACCURACY_LONG_HORIZON=1 -DCS_ACCURACY_RK5=1 $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
$(BUILD_DIR)/core_structural_rk5_switch_test: tests/core_structural_switch_accuracy_test.c $(BUILD_DIR)/libcore_structural.a Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) -DCS_SWITCH_RK5=1 $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-rk5
test-rk5: $(BUILD_DIR)/core_structural_rk5_phase_test $(BUILD_DIR)/core_structural_rk5_switch_test $(BUILD_DIR)/core_structural_rk5_small_fast_test
	$(BUILD_DIR)/core_structural_rk5_phase_test
	$(BUILD_DIR)/core_structural_rk5_switch_test
	$(BUILD_DIR)/core_structural_rk5_small_fast_test
test: test-rk5

$(BUILD_DIR)/core_structural_rk5_small_fast_test: tests/core_structural_nonlinear_accuracy_test.c $(BUILD_DIR)/libcore_structural.a Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) -DCS_ACCURACY_HIGH_FREQUENCY=1 -DCS_ACCURACY_LONG_HORIZON=1 -DCS_ACCURACY_RK5=1 -DCS_ACCURACY_SMALL_AMPLITUDE=1 $< $(BUILD_DIR)/libcore_structural.a -lm -o $@

$(BUILD_DIR)/core_structural_event_restart_test: tests/core_structural_event_restart_test.c $(BUILD_DIR)/libcore_structural.a Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
$(BUILD_DIR)/core_structural_event_coupled_test: tests/core_structural_switch_accuracy_test.c $(BUILD_DIR)/libcore_structural.a Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) -DCS_SWITCH_RK5=1 -DCS_SWITCH_EVENTS=1 $< $(BUILD_DIR)/libcore_structural.a -lm -o $@
.PHONY: test-events
test-events: $(BUILD_DIR)/core_structural_event_restart_test $(BUILD_DIR)/core_structural_event_coupled_test
	$(BUILD_DIR)/core_structural_event_restart_test
	$(BUILD_DIR)/core_structural_event_coupled_test
test: test-events

.PHONY: test-contact
test: test-contact
$(BUILD_DIR)/contact_test: tests/core_structural_contact_test.c src/core_structural_contact.c include/core_structural_contact.h include/core_structural.h
	@mkdir -p $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) tests/core_structural_contact_test.c src/core_structural_contact.c -lm -o $@
test-contact: $(BUILD_DIR)/contact_test
	$(BUILD_DIR)/contact_test

# Cancellation/forward-accuracy guard for the existing spatial linear owner.
$(BUILD_DIR)/core_structural_spatial_accuracy_test: tests/core_structural_spatial_accuracy_test.c $(BUILD_DIR)/libcore_structural.a src/core_structural_spatial_frame_internal.h Makefile FORCE
	$(CC) $(CPPFLAGS) $(CFLAGS) $< $(BUILD_DIR)/libcore_structural.a $(LDFLAGS) -o $@
.PHONY: test-spatial-accuracy
test-spatial-accuracy: $(BUILD_DIR)/core_structural_spatial_accuracy_test
	$(BUILD_DIR)/core_structural_spatial_accuracy_test
test: test-spatial-accuracy
