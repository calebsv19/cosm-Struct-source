"""Explicit dynamic property and prescribed-motion contract; no inferred inertia."""
from fractions import Fraction
from copy import deepcopy
from drawer.document import reference as static_reference,validate as validate_static
from mounting.document import basis,number,records,vector
from ss4.contracts import closed,identifier,require
SCHEMA='structural_sim_drawer_vibration_v1'


def validate(d):
    closed(d,('schema','id','static_study','inertia','damping','excitation','integration'))
    require(d['schema']==SCHEMA,'Unknown drawer vibration schema','unsupported');identifier(d['id']);validate_static(d['static_study'])
    require(len(d['static_study']['configurations'])<=3,'Vibration profile admits at most three held positions','capacity')
    props=records(d['inertia'],17);bodies=[d['static_study']['drawer'],*d['static_study']['contents']]
    require(set(props)=={p['id'] for p in bodies},'Exactly one explicit inertia tensor per moving mass required','invalid_model')
    for p in props.values():
        closed(p,('id','inertia_kg_m2','basis'));vector(p['inertia_kg_m2'],9);basis(p['basis'])
    c=d['damping'];closed(c,('alpha_m_per_s','beta_k_s','basis'));basis(c['basis'])
    for f in ('alpha_m_per_s','beta_k_s'):
        number(c[f]);require(c[f]>=0,'Damping must be passive','invalid_model')
    e=d['excitation'];closed(e,('component','history','basis'));basis(e['basis'])
    require(type(e['component']) is int and 0<=e['component']<=2,'Only common translational base motion admitted','unsupported')
    h=e['history'];closed(h,('interpolation','outside','knots'))
    require(h['interpolation']=='smooth' and h['outside']=='hold','Base history requires C2 smooth/hold interpolation','unsupported')
    require(isinstance(h['knots'],list) and 2<=len(h['knots'])<=16,'Base knot capacity','capacity')
    times=[]
    for k in h['knots']:
        closed(k,('time_s','value'));number(k['time_s']);number(k['value']);times.append(k['time_s'])
    require(times[0]==0 and h['knots'][0]['value']==0 and all(b>a for a,b in zip(times,times[1:])),
            'Base knots need increasing time and zero initial displacement','invalid_model')
    g=d['integration'];closed(g,('duration_s','step_denominators'))
    number(g['duration_s'],True);require(times[-1]<=g['duration_s'],'History exceeds run duration','invalid_model')
    denominators=g['step_denominators']
    require(isinstance(denominators,list) and len(denominators)==3 and all(type(x) is int and 1<=x<=1000000 for x in denominators),
            'Exactly three bounded integer step denominators required','invalid_model')
    require(denominators[1]==2*denominators[0] and denominators[2]==2*denominators[1],'Require nested factor-two time grids','invalid_model')
    for n in denominators:
        steps=Fraction(str(g['duration_s']))*n
        require(steps.denominator==1 and 1<=steps<=4096,'Duration off grid or exceeds4096ticks','capacity')
    return d


def reference():
    def assumed(s):return dict(status='assumed',source=s)
    static=static_reference()
    return dict(schema=SCHEMA,id='drawer_vibration_reference',static_study=static,
        inertia=[dict(id=p['id'],inertia_kg_m2=I,basis=assumed('Synthetic positive physical tensor about this body COM, in world axes; not measured contents inertia')) for p,I in
                 [(static['drawer'],[.08,0,0,0,.10,0,0,0,.15]),(static['contents'][0],[.2,0,0,0,.3,0,0,0,.4])]],
        damping=dict(alpha_m_per_s=.4,beta_k_s=2e-6,basis=assumed('Passive global Rayleigh screen, not calibrated neoprene, friction or joint damping')),
        excitation=dict(component=2,history=dict(interpolation='smooth',outside='hold',knots=[dict(time_s=t,value=v) for t,v in [(0,0),(.02,5e-5),(.04,-5e-5),(.06,0),(.12,0)]]),basis=assumed('Synthetic common vertical base displacement; not a measured vehicle spectrum or service rating')),
        integration=dict(duration_s=.12,step_denominators=[4000,8000,16000]))
