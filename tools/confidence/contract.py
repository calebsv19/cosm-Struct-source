"""Declared before evaluating the selected frame; no tolerance auto-tuning."""
CONTRACT=dict(schema='structural_sim_confidence_contract_v1',meshes=[1,2,4,5],time_steps_s=[.001,.0005,.00025],
    duration_s=.5,sample_interval_s=.005,excitation_scale=50.,
    limits=dict(mesh_translation_relative=.02,mesh_stress_relative=.05,mesh_joint_moment_relative=.05,
                timestep_translation_relative=.002,timestep_stress_relative=.005,timestep_joint_moment_relative=.005,
                frequency_relative=.01,modal_assurance=.90,cluster_gap_relative=.01,
                energy_defect_relative=.0001,energy_defect_absolute_j=1e-10,ledger_relative=1e-8,
                force_residual_n=1e-6,moment_residual_nm=1e-6,mass_relative=1e-10))
