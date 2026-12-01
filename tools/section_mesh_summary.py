#!/usr/bin/env python3
"""Final common-fine-time comparison and ambiguity-aware peak locations."""
import argparse
from pathlib import Path
from braced_frame_assembly import encoded
from section_mesh import read,gather
from section_mesh_diagnostics import compare,parent_peaks
from ss4.contracts import digest,require


def candidates(record):
    peaks=parent_peaks(record);maximum=max(m['maximum_stress_pa'] for m in peaks.values())
    # Reporting band only: preserve almost equal symmetric maxima instead of
    # interpreting a roundoff-dependent winning parent as location migration.
    return [dict(parent=p,stress_pa=m['maximum_stress_pa'],station=m['parent_station'],time_s=m['stress_time_s']) for p,m in peaks.items() if maximum-m['maximum_stress_pa']<=1e-6*max(1.,maximum)]


def run(root,output):
    report=read(root);records=gather(root,report);require(not Path(output).exists(),'Final analysis output already exists')
    final=compare(records['m7-vibration-125us'],records['m8-vibration-125us'])
    result=dict(schema='structural_sim_section_mesh_final_v1',study_summary_sha256=report['content_sha256'],source_sha256=digest(Path(__file__).read_bytes()),fine_record_hashes={name:records[name]['content_sha256'] for name in ['m7-vibration-125us','m8-vibration-125us']},final_common_dt_s=.000125,final_spatial_comparison=final,governing_candidates={name:candidates(record) for name,record in records.items()},candidate_band_scope='One part per million reporting band only; no averaging and no change to convergence thresholds.',status='selected_spatial_time_screens_pass' if report['assessment']['status']=='selected_spatial_time_screens_pass' and final['status']=='within_tolerance' else 'needs_refinement')
    result['content_sha256']=digest(encoded(result));Path(output).write_bytes(encoded(result));return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--workspace',required=True,type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args();print(encoded(run(a.workspace,a.output)).decode())
