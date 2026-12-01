"""Presentation-only physical fields and linked identity, using accepted native results."""
import math
from ss4.contracts import require

QUANTITIES = [
 ('temperature_k', 'Temperature', 'K', False),
 ('delta_temperature_k', 'T minus stress-free reference', 'K', True),
 ('thermal_strain', 'Prescribed thermal strain', 'strain', True),
 ('elastic_strain', 'Mean elastic axial strain', 'strain', True),
 ('total_strain', 'Mean total axial strain', 'strain', True),
 ('axial_force_n', 'Mean axial force (tension positive)', 'N', True),
 ('axial_stress_pa', 'Mean axial stress (tension positive)', 'Pa', True),
 ('displacement_m', 'Translation magnitude', 'm', False),
 ('reaction_n', 'Supported-node reaction magnitude', 'N', False),
]

def enrich(f):
 model=f['model'];members={m['id']:m for m in f['result']['members']}
 materials={m['id']:m for m in model['materials']}
 sections={s['id']:s for s in model['sections']}
 supported={s['node'] for s in model['supports']}
 nodes={n['id']:n for n in f['result']['nodes']}
 for c in f['cells']:
  r=members[c['member']];c['delta_temperature_k']=c['temperature_k']-c['stress_free_temperature_k']
  c['thermal_strain']=r['thermal_strain'];c['elastic_strain']=r['mean_elastic_axial_strain'];c['total_strain']=r['mean_total_axial_strain']
  c['axial_stress_pa']=materials[c['material']]['youngs_modulus_pa']*c['elastic_strain']
  c['axial_force_n']=c['axial_stress_pa']*sections[c['section']]['area_m2']
  c['member_result']=r
 cells={c['member']:c for c in f['cells']}
 for p in f['points']:
  p['fields']['displacement_m']=math.hypot(*p['u'])
  if p['kind']=='members':
   c=cells.get(p['id'])
   p['thermal_available']=c is not None
   if c is not None:
    p['thermal_cell_id']=c['cell_id']
    for key,_,_,_ in QUANTITIES[:7]:p['fields'][key]=c[key]
   else:
    r=members[p['id']];m=next(m for m in model['members'] if m['id']==p['id']);stress=materials[m['material']]['youngs_modulus_pa']*r['mean_elastic_axial_strain']
    p['fields'].update(elastic_strain=r['mean_elastic_axial_strain'],total_strain=r['mean_total_axial_strain'],axial_stress_pa=stress,axial_force_n=stress*sections[m['section']]['area_m2'])
   if 'assembly' in f:
    classification=next(x for x in f['assembly']['members'] if p['id'] in x['derived_members'])
    p['parent_member']=classification['member'];p['thermal_mode']=classification['mode']
    p['source_id']=classification.get('source_id')
  if p['kind']=='nodes' and p['id'] in supported:p['fields']['reaction_n']=math.hypot(*nodes[p['id']]['reaction'][:3])
  if p['kind']=='supports':
   n=nodes[p['raw']['node']];p['u']=n['displacement'][:3];p['fields']['displacement_m']=math.hypot(*p['u']);p['fields']['reaction_n']=math.hypot(*n['reaction'][:3]);p['supported_node_result']=n
 f['summary']=dict(translation_scope='maximum over accepted nodes only; no interior member maximum claim',max_translation_m=max(math.hypot(*n['displacement'][:3]) for n in nodes.values()),
                  max_compression_pa=max(r['maximum_compression_pa'] for r in members.values()),
                  max_tension_pa=max(r['maximum_tension_pa'] for r in members.values()),
                  max_support_reaction_n=max((math.hypot(*nodes[n]['reaction'][:3]) for n in supported),default=0))
 return f

def compatible(a,b):
 if a.get('time_identity')=='assembly_case' or b.get('time_identity')=='assembly_case':
  from .assembly_inspection import compatible as assembly_compatible
  assembly_compatible(a,b)
 else:require(a['provenance']['source']['result_sha256']==b['provenance']['source']['result_sha256'],
         'Comparison requires the same exact thermal observation source','unsupported')
 require([f['thermal_sample'] for f in a['frames']]==[f['thermal_sample'] for f in b['frames']],
         'Comparison requires the same retained sample/time grid','unsupported')
 for x,y in zip(a['frames'],b['frames']):
  for key in ('nodes','members','materials','sections'):require(x['model'][key]==y['model'][key], 'Comparison geometry/mechanical assignment differs','unsupported')
  require([{k:v for k,v in c.items() if k!='member_result' and k not in ('elastic_strain','total_strain','axial_stress_pa','axial_force_n')} for c in x['cells']]==
          [{k:v for k,v in c.items() if k!='member_result' and k not in ('elastic_strain','total_strain','axial_stress_pa','axial_force_n')} for c in y['cells']],
          'Comparison cell/temperature/reference assignments differ','unsupported')
