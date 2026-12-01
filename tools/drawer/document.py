"""Closed SI drawer study; equivalent slide properties are authored, not inferred."""
from mounting.document import basis, number, records, text, vector
from ss4.contracts import closed, identifier, require

SCHEMA='structural_sim_drawer_study_v1'


def validate(d):
    closed(d, ('schema','id','reference','geometry','acceleration_m_s2','drawer','contents',
               'cabinet','slides','configurations','response_displacement_limit_m'), ('load_entries',))
    require(d['schema']==SCHEMA,'Unsupported drawer study','unsupported');identifier(d['id'])
    closed(d['reference'],('id','revision','frame','geometry_basis'))
    for x in d['reference'].values():text(x)
    g=d['geometry'];closed(g,('mount_span_m','slide_spacing_m','drawer_length_m','maximum_travel_m','slide_height_m'))
    for x in g.values():number(x,True)
    vector(d['acceleration_m_s2']);number(d['response_displacement_limit_m'],True)
    for p in [d['drawer'],*records(d['contents'],16).values()]:
        closed(p,('id','mass_kg','com_m','basis'));identifier(p['id']);number(p['mass_kg'],True);vector(p['com_m']);basis(p['basis'])
    payload_ids=[d['drawer']['id']]+[p['id'] for p in d['contents']]
    require(len(set(payload_ids))==len(payload_ids),'Duplicate drawer/body payload ID','invalid_model')
    c=d['cabinet'];closed(c,('support_mode','material','section','mount_stiffness','basis','product_ref'))
    require(c['support_mode'] in ('fixed_fixture','elastic_mounts'),'Unknown cabinet support mode','unsupported')
    vector(c['mount_stiffness'],6)
    require(all(k>0 for k in c['mount_stiffness']),'Elastic mount stiffness must be positive on all six coordinates','invalid_model')
    basis(c['basis']);text(c['product_ref'])
    closed(c['material'],('youngs_modulus_pa','shear_modulus_pa','poisson_ratio','density_kg_m3'))
    for f in ('youngs_modulus_pa','shear_modulus_pa','density_kg_m3'):number(c['material'][f],True)
    number(c['material']['poisson_ratio'])
    closed(c['section'],('area_m2','iy_m4','iz_m4','torsion_j_m4','extreme_y_m','extreme_z_m'))
    for x in c['section'].values():number(x,True)
    slides=records(d['slides'],2)
    require(set(slides)=={'left','right'},'Exactly left and right slide descriptions required','invalid_model')
    for s in slides.values():
        closed(s,('id','hardware_ref','mounting_ref','orientation','member_length_m','installation_conditions','rating'))
        for f in ('hardware_ref','mounting_ref','installation_conditions'):text(s[f])
        require(s['orientation']=='vertical_side_mount','Only the declared vertical side-mount profile is admitted','unsupported')
        number(s['member_length_m'],True)
        r=s['rating'];closed(r,('status','rated_load_n','scope','source','conditions'))
        require(r['status'] in ('unavailable','supplied') and r['scope'] in ('pair','single_slide'),
                'Invalid hardware rating evidence','invalid_model')
        number(r['rated_load_n']);text(r['source']);text(r['conditions'])
        require((r['status']=='unavailable' and r['rated_load_n']==0) or
                (r['status']=='supplied' and r['rated_load_n']>0),'Rating value/status mismatch','invalid_model')
    configurations=records(d['configurations'],16)
    require(configurations,'At least one drawer configuration is required','invalid_model')
    for c in configurations.values():
        closed(c,('id','extension_m','slide_stiffness_n_per_m','stiffness_basis'))
        number(c['extension_m']);require(0<=c['extension_m']<=g['maximum_travel_m'],'Drawer extension outside authored travel','invalid_model')
        closed(c['slide_stiffness_n_per_m'],('left','right'))
        for values in c['slide_stiffness_n_per_m'].values():
            vector(values);require(all(x>0 for x in values),'Equivalent slide springs must be passive on all translations','invalid_model')
        basis(c['stiffness_basis'])
    if 'load_entries' in d:
        from .observations import validate_entries
        validate_entries(d)
    return d


def reference():
    def assumed(source='Synthetic input, not a measured slide or cabinet property'):
        return dict(status='assumed',source=source)
    return dict(schema=SCHEMA,id='drawer_extension_reference',
        reference=dict(id='synthetic_drawer_bay',revision='1',frame='X outward travel, Y across drawer (+right), Z up',geometry_basis='Synthetic cabinet rail/mount geometry; not actual101 fabrication geometry'),
        geometry=dict(mount_span_m=.4,slide_spacing_m=.5,drawer_length_m=.4,maximum_travel_m=.45,slide_height_m=.4),
        acceleration_m_s2=[0,0,-9.80665],response_displacement_limit_m=.005,
        drawer=dict(id='drawer_body',mass_kg=5,com_m=[.2,0,0],basis=assumed()),
        contents=[dict(id='contents',mass_kg=20,com_m=[.2,.1,0],basis=assumed('Eccentric lumped contents reference; not a slide rating load pattern'))],
        cabinet=dict(support_mode='elastic_mounts',material=dict(youngs_modulus_pa=8e9,shear_modulus_pa=3.2e9,poisson_ratio=.25,density_kg_m3=550),
                     section=dict(area_m2=.04*.06,iy_m4=.04*.06**3/12,iz_m4=.06*.04**3/12,torsion_j_m4=7.5e-7,extreme_y_m=.02,extreme_z_m=.03),
                     mount_stiffness=[2e6,2e6,2e6,2e4,2e4,2e4],basis=assumed('Two effective cabinet rails with finite six-coordinate cabinet fixture mounts'),product_ref='Synthetic effective rail, not a specified wood product'),
        slides=[dict(id=side,hardware_ref='unspecified_slide_'+side,mounting_ref='synthetic_mount_pattern',orientation='vertical_side_mount',member_length_m=.45,
                     installation_conditions='Unknown holes, fasteners, screw engagement, board properties, slide clearances and installation tolerances',
                     rating=dict(status='unavailable',rated_load_n=0,scope='pair',source='No manufacturer rating supplied',conditions='Length, extension, orientation, width, load distribution, cycles and mounting pattern must be verified')) for side in ('left','right')],
        configurations=[dict(id=key,extension_m=x,slide_stiffness_n_per_m=dict(left=[1e6,1e6,2e6],right=[1e6,1e6,2e6]),
                             stiffness_basis=assumed('Equivalent translational support at cabinet mounting points; no internal ball/bearing force interpretation'))
                        for key,x in [('closed',0),('intermediate',.225),('extended',.45)]])
