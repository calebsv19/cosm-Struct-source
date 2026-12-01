"""Locate physical motion divergence in stored forcing/free-vibration windows."""
import json
import math


def localize(coarse, fine):
    """Call after the physical-subject/time-grid checks in diagnostics.compare."""
    a,b=coarse['result'],fine['result']
    model=json.loads(fine['model_text'])
    frame_nodes={m[end] for m in model['members'] if not m['id'].startswith('brace-') for end in ('node_a','node_b')}
    order=b['full_order'];translations=[i for i,d in enumerate(order) if d['component']<2]
    frame=[i for i in translations if order[i]['id'] in frame_nodes]
    roof=[i for i in translations if order[i]['id'] in ('n20','n21','n22') and order[i]['component']==0]
    scales=dict(all=0.,frame=0.,roof_mean=0.);rows=[]
    def velocity(result,sample,i):
        return sum(value*sample['v'][int(column)] for column,value in result['expansion'][i])
    for sa,sb in zip(a['samples'],b['samples']):
        ua=[sa['total_u'][i]-a['equilibrium_u'][i] for i in range(len(order))]
        ub=[sb['total_u'][i]-b['equilibrium_u'][i] for i in range(len(order))]
        errors={i:abs(ua[i]-ub[i]) for i in translations}
        at=max(translations,key=errors.__getitem__);host=max(frame,key=errors.__getitem__)
        roof_a=sum(ua[i] for i in roof)/len(roof);roof_b=sum(ub[i] for i in roof)/len(roof)
        scales['all']=max(scales['all'],max(abs(ub[i]) for i in translations))
        scales['frame']=max(scales['frame'],max(abs(ub[i]) for i in frame))
        scales['roof_mean']=max(scales['roof_mean'],abs(roof_b))
        rows.append(dict(time_s=sb['time_s'],all_error_m=errors[at],governing=dict(order[at]),
                         frame_error_m=errors[host],frame_governing=dict(order[host]),roof_mean_error_m=abs(roof_a-roof_b),
                         physical_velocity_error_m_s=max(abs(velocity(a,sa,i)-velocity(b,sb,i)) for i in translations)))
    period=fine['experiment']['forcing']['period_s'];release=period*fine['experiment']['forcing']['cycles'];end=fine['experiment']['dynamics']['duration_s'];windows=[]
    counters=('trials','time_refinements','work_refinements','switch_refinements','ceiling_refinements','event_leaf_steps')
    for j in range(math.ceil(end/period)):
        start,stop=j*period,min(end,(j+1)*period)
        indexes=[i for i,r in enumerate(rows) if start-1e-10<=r['time_s']<=stop+1e-10]
        if not indexes:continue
        group=[rows[i] for i in indexes];worst=max(group,key=lambda r:r['all_error_m'])
        counts={}
        for name,result in [('coarse',a),('fine',b)]:
            first,last=result['samples'][indexes[0]].get('accuracy'),result['samples'][indexes[-1]].get('accuracy')
            counts[name]={k:last[k]-first[k] for k in counters} if first is not None and last is not None else None
        windows.append(dict(start_s=start,end_s=stop,phase='forced' if stop<=release+1e-10 else 'free_vibration',
                            maximum_error_m=worst['all_error_m'],at_s=worst['time_s'],governing=worst['governing'],
                            all_motion_relative=worst['all_error_m']/max(scales['all'],1e-12),
                            frame_motion_relative=max(r['frame_error_m'] for r in group)/max(scales['frame'],1e-12),
                            roof_mean_relative=max(r['roof_mean_error_m'] for r in group)/max(scales['roof_mean'],1e-12),
                            maximum_velocity_error_m_s=max(r['physical_velocity_error_m_s'] for r in group),internal_counters=counts))
    return dict(release_s=release,normalizing_peak_m=scales,windows=windows,samples=rows,
                scope='Matched stored times; frame group uses actual beam/column nodes, roof uses mean sway. Shared-boundary samples may appear in both adjacent windows. Counter differences cover stored endpoints; no continuous-time error bound.')
