import copy,json
from braced_frame_assembly import encoded
from confidence.convergence import compare
from .author import check_model
from .recovery import recover

def view(record,projection,enhanced):
    scene=json.loads(record['model_text']);masses=json.loads(record['request_text'])['masses'];base,ledger,metadata=check_model(scene,masses,projection)
    out=dict(record,model_text=encoded(base).decode())
    # This view is deliberately not serialized or resealed as a native record.
    # The comparison law is distributed member gravity, not identical derived
    # nodal load arrays. All original arrays and source projection stay sealed.
    if enhanced:out['result'],recovery=recover(scene,record['result'],projection)
    else:recovery=None
    return out,recovery

def compare_loaded(a,b,pa,pb,limits,kind):
    va,_=view(a,pa,False);vb,_=view(b,pb,False);raw=compare(va,vb,limits,kind)
    va,_=view(a,pa,True);vb,_=view(b,pb,True);enhanced=compare(va,vb,limits,kind)
    return dict(status='within_tolerances' if raw['status']=='within_tolerances' and enhanced['status']=='within_tolerances' else 'needs_refinement',native_constitutive_end=raw,gravity_enhanced_section=enhanced,scope='Both raw native strain-energy end stress and reference uniform-gravity particular section recovery graded under unchanged tolerances. Physical law and generated load identity checked before comparing meshes; raw records remain unchanged.')
