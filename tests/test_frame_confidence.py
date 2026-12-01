"""Diagnostic semantics, actual coarse/fine findings and solver-free lifecycle."""
import argparse,copy,json,sys,tempfile
from pathlib import Path
from unittest.mock import patch
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'tools'))
from confidence.contract import CONTRACT
from confidence.frame import model,gravity_ledger,inventory
from confidence.gravity import assess as gravity,complete_nodal_control
from confidence.geometry import interpolate,expansion
from confidence.modes import assignment,mac,subspace_mac,compare as mode_compare
from confidence.energy import assess as energy
from confidence.convergence import compare as convergence
from confidence.runner import read_report,run,read_record
from ss4.contracts import Refusal
from braced_frame_assembly import encoded
p=argparse.ArgumentParser();p.add_argument('--workspace',type=Path,required=True);p.add_argument('--reuse-workspace',type=Path,required=True);p.add_argument('--nonlinear-native',type=Path,required=True);p.add_argument('--modes-native',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);checks=0;limits=CONTRACT['limits']
def check(v,label):
 global checks
 checks+=1
 if not v:raise AssertionError(label)
def refuses(f,label):
 try:f()
 except (ValueError,Refusal):check(True,label)
 else:raise AssertionError(label)
report=read_report(a.workspace);s,m=model(4);ledger=gravity_ledger(s,m);mass=sum(inventory(s,m).values());base=read_record(a.reuse_workspace,'braced-large-250us');fine=read_record(a.workspace,'history-m5-250us')
check(assignment([[.9,.8],[.89,.1]])==[1,0],'Global assignment avoids greedy trap')
M=np.diag([2.,5.]);vectors=np.eye(2);permuted=vectors[:,::-1]*np.array([-1,1]);check(assignment(mac(vectors,permuted,M))==[1,0],'Sign/permutation independent MAC')
rotation=np.array([[1,-1],[1,1]])/np.sqrt(2);check(subspace_mac(vectors,rotation,M)>.999999,'Degenerate subspace invariant under rotation')
scene=dict(nodes=[dict(id=f'n{i}',x_m=float(i),y_m=0.) for i in range(6)],members=[]);order=[dict(id=f'n{i//3}',component=i%3) for i in range(16)]
fake=dict(full_order=order,free_coordinates=16,expansion=[[[i,1.]] for i in range(16)],mass=np.eye(16).ravel().tolist(),modes=[dict(frequency_hz=float(i+1),vector=np.eye(16)[:,i].tolist()) for i in range(16)])
fake['modes'][1]['frequency_hz']=1.;fake['stiffness']=np.diag([(2*np.pi*m['frequency_hz'])**2 for m in fake['modes']]).ravel().tolist();rotated=copy.deepcopy(fake)
for i in range(2):v=np.eye(16)[:,:2]@rotation[:,i];rotated['modes'][i]['vector']=v.tolist()
tracked=mode_compare(scene,rotated,scene,fake,limits);check(tracked['status']=='within_tolerances' and tracked['pairs'][0]['identity']=='cluster_only','Close modes accepted only as a subspace')
rotated['modes'][1]['frequency_hz']=1.03;check(mode_compare(scene,rotated,scene,fake,limits)['status']!='within_tolerances','Shape agreement cannot conceal frequency error')
edge=copy.deepcopy(fake)
for i in range(10,16):edge['modes'][i]['frequency_hz']=11.
check(mode_compare(scene,edge,scene,edge,limits)['status']!='within_tolerances','Truncated close-mode cluster remains ambiguous')
check(gravity(s,m,mass,None,limits)['status']=='unknown','Absent attribution remains unknown')
check(gravity(s,m,mass,ledger,limits)['status']=='missing_gravity','Actual member gravity omission detected')
control,control_ledger=complete_nodal_control(s,m,ledger);check(gravity(control,m,mass,control_ledger,limits)['status']=='complete','Explicit complete weight control')
shifted=copy.deepcopy(control);next(load for load in shifted['loads'] if load['id']=='weight-column-1-0-e1-a')['target']='n22';moment_check=gravity(shifted,m,mass,control_ledger,limits)
check(moment_check['load_reconstruction_error']==0 and 'member:column-1-0-e1' in moment_check['incorrect_weight_sources'],'Correct total weight with wrong gravity moment rejected')
bad=copy.deepcopy(control_ledger);bad['weight_allocations'][6]['load_id']='load-2-2';check(gravity(control,m,mass,bad,limits)['status']=='inconsistent_attribution','Spatially incorrect allocation/reconstruction rejected')
bad=copy.deepcopy(control);bad['loads'][0]['components'][1]-=1;check(gravity(bad,m,mass,control_ledger,limits)['status']=='inconsistent_attribution','Changed load bytes invalidate attribution')
check(gravity(control,m,mass+1,control_ledger,limits)['status']=='inconsistent_attribution','Mass inventory discrepancy detected')
down=copy.deepcopy(s);down_ledger=copy.deepcopy(ledger)
for load,at in zip(down['loads'],down_ledger['imposed_allocations']):load['components'][1]-=(mass-200)*9.80665/6;at['components'][1]-=(mass-200)*9.80665/6
check(gravity(down,m,mass,down_ledger,limits)['status']=='missing_gravity','Downward imposed load cannot masquerade as weight')
bad=copy.deepcopy(ledger);bad['weight_allocations'][0]['source']='unknown';refuses(lambda:gravity(s,m,mass,bad,limits),'Unknown mass source refuses')
for source,target in ((base,fine),(fine,base)):
 ss=json.loads(source['model_text']);ts=json.loads(target['model_text']);rr=source['result'];tr=target['result'];lookup={n['id']:n for n in ss['nodes']};omega=.003
 vals=np.array([(-omega*lookup[d['id']]['y_m'],omega*lookup[d['id']]['x_m'],omega)[d['component']] for d in rr['full_order']]);mapped=interpolate(ss,rr,vals,ts,tr);nodes={n['id']:n for n in ts['nodes']};expected=np.array([(-omega*nodes[d['id']]['y_m'],omega*nodes[d['id']]['x_m'],omega)[d['component']] for d in tr['full_order']]);check(np.max(abs(mapped-expected))<1e-12,'Mesh comparison preserves rigid-body shape despite station-ID collisions')
refuses(lambda:convergence(base,dict(fine,native=dict(fine['native'],binary_sha256='changed')),limits,'mesh'),'Different solver identity rejected')
bad=copy.deepcopy(fine);sc=json.loads(bad['model_text']);sc['materials'][0]['youngs_modulus_pa']*=2;bad['model_text']=encoded(sc).decode();refuses(lambda:convergence(base,bad,limits,'mesh'),'Changed material is not mesh convergence')
bad=copy.deepcopy(fine);sc=json.loads(bad['model_text']);next(n for n in sc['nodes'] if '-n' in n['id'])['x_m']+=.001;bad['model_text']=encoded(sc).decode();refuses(lambda:convergence(base,bad,limits,'mesh'),'Changed interior geometry is not mesh convergence')
bad=copy.deepcopy(fine);req=json.loads(bad['request_text']);req['excitation']=[2*x for x in req['excitation']];bad['request_text']=encoded(req).decode();refuses(lambda:convergence(base,bad,limits,'mesh'),'Changed forcing rejected')
bad=copy.deepcopy(fine);bad['result']['samples'][1]['time_s']+=.001;refuses(lambda:convergence(base,bad,limits,'mesh'),'Mismatched time samples rejected')
check(report['mesh']['1-to-2']['status']=='needs_refinement','Real coarse mesh is flagged')
check(report['summary']['mesh_global']=='within_tolerances' and report['summary']['mesh_local_stress']=='needs_refinement','Actual global/local split retained')
check(report['time_step']['0.001-to-0.0005']['status']=='needs_refinement' and report['time_step']['0.0005-to-0.00025']['status']=='within_tolerances','Coarse and successful time-step cases')
check(report['mode_tracking']['1-to-2']['status']!='within_tolerances' and report['mode_tracking']['4-to-5']['status']=='within_tolerances','Coarse and successful native mode cases')
check(report['capacity_probe']['status']=='refused' and '256' in report['capacity_probe']['diagnostic'],'Native capacity stop is explicit')
check(report['energy']['m1-250us']['status']=='within_tolerances' and report['mesh']['1-to-2']['translation_relative_difference']>.5,'Good energy does not imply a resolved mesh')
bad=copy.deepcopy(base['result']);bad['samples'][-1]['damping_work_j']=-1;check(energy(bad,limits)['status']=='needs_attention','Negative/nonmonotonic damping flagged')
bad=copy.deepcopy(base['result']);bad['samples'][10]['members'][0]['energy_j']+=1;check(energy(bad,limits)['status']=='needs_attention','Member/global energy mismatch flagged')
bad=copy.deepcopy(base['result']);bad['status']='stopped';check(energy(bad,limits)['status']=='incomplete','Stopped history never marked converged')
bad=copy.deepcopy(base['result']);bad['maximum_energy_defect_j']=1e5;check(energy(bad,limits)['status']=='needs_attention','Energy defect threshold effective')
quiet=copy.deepcopy(base['result']);quiet['samples']=[copy.deepcopy(quiet['samples'][0])];quiet['maximum_energy_defect_j']=0.;q=energy(quiet,limits);check(q['status']=='within_tolerances' and q['relative_defect'] is None,'Zero-motion energy is finite and explicitly unnormalized')
large=copy.deepcopy(quiet);large['held_energy_j']=1e9;v=large['samples'][0];v['strain_energy_j']=1e9+.011;v['external_work_j']=.01;v['energy_defect_j']=v['strain_energy_j']-large['held_energy_j']-.01
for e in v['members']:e['energy_j']=0.
for e in v['connections']:e['energy_j']=0.
v['members'][0]['energy_j']=v['strain_energy_j'];large['maximum_energy_defect_j']=abs(v['energy_defect_j']);check(energy(large,limits)['status']=='needs_attention','Large held energy cannot conceal motion-energy defect')
with patch('subprocess.run',side_effect=AssertionError('Read/resume invoked solver')),patch('confidence.runner.execute',side_effect=AssertionError('Resume advanced time')),patch('confidence.runner.mode_run',side_effect=AssertionError('Resume solved modes')):
 check(read_report(a.workspace)['content_sha256']==report['content_sha256'],'Offline sealed report')
 check(run(a.nonlinear_native,a.modes_native,a.workspace,a.reuse_workspace,True)['content_sha256']==report['content_sha256'],'Completed same-identity resume does not execute')
with tempfile.TemporaryDirectory(prefix='confidence-read-test-') as temp:
 path=Path(temp)/'confidence-report.json';path.write_bytes((a.workspace/'confidence-report.json').read_bytes());check(read_report(temp)['summary']==report['summary'],'Isolated report needs no original models or solvers')
 bad=json.loads(path.read_text());bad['summary']['mesh']='within_tolerances';path.write_bytes(encoded(bad));refuses(lambda:read_report(temp),'Tampered summary refused')
(a.output/'result.json').write_bytes(encoded(dict(passed=True,checks=checks,findings=report['summary'])));print('Passed',checks)
