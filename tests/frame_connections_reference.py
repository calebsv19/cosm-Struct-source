"""Validation-only quadrature plus SVD constraint nullspace for flexible joints.

The native operators/constraint reduction/eigensolver are not imported. Springs
add k*(theta_b-theta_a)^2/2; exact translations are eliminated through a separate
orthonormal nullspace. Full physical mode vectors feed the existing exact-pulse
analytical reference (not a time integrator).
"""
import numpy as np


def assemble(scene,axial_members=()):
    nodes={v['id']:(i,np.array([v['x_m'],v['y_m']])) for i,v in enumerate(scene['nodes'])}
    n=3*len(nodes);k=np.zeros((n,n));mass=np.zeros((n,n));force=np.zeros(n);constraints=[]
    materials={v['id']:v for v in scene['materials']};sections={v['id']:v for v in scene['sections']}
    elements={};points,weights=np.polynomial.legendre.leggauss(4)
    for member in scene['members']:
        ia,a=nodes[member['node_a']];ib,b=nodes[member['node_b']]
        length=np.linalg.norm(b-a);c,s=(b-a)/length
        t=np.array([[c,s,0,0,0,0],[-s,c,0,0,0,0],[0,0,1,0,0,0],
                    [0,0,0,c,s,0],[0,0,0,-s,c,0],[0,0,0,0,0,1.]])
        sec=sections[member['section']];mat=materials[member['material']]
        area=sec['width_m']*sec['height_m'];inertia=area*sec['height_m']**2/12
        kl=np.zeros((6,6));ml=np.zeros((6,6));axial=np.array([-1,0,0,1,0,0])/length
        for point,weight in zip(points,weights):
            x=(point+1)/2;w=weight*length/2
            curvature=np.array([0,(-6+12*x)/length**2,(-4+6*x)/length,0,(6-12*x)/length**2,(-2+6*x)/length])
            nx=np.array([1-x,0,0,x,0,0])
            ny=np.array([0,1-3*x*x+2*x**3,length*(x-2*x*x+x**3),0,3*x*x-2*x**3,length*(-x*x+x**3)])
            if member['id'] in axial_members:ny=np.array([0,1-x,0,0,x,0])
            kl+=w*mat['youngs_modulus_pa']*(area*np.outer(axial,axial)+inertia*np.outer(curvature,curvature))
            ml+=w*mat['density_kg_m3']*area*(np.outer(nx,nx)+np.outer(ny,ny))
        ix=np.array([3*ia+j for j in range(3)]+[3*ib+j for j in range(3)])
        k[np.ix_(ix,ix)]+=t.T@kl@t;mass[np.ix_(ix,ix)]+=t.T@ml@t
        elements[member['id']]=(ix,t,kl)
    for load in scene['loads']:
        i=3*nodes[load['target']][0];force[i:i+3]+=load['components'][:3]
    for support in scene['supports']:
        for component in range(3):
            if support['dof_mask'] & (1<<component):
                row=np.zeros(n);row[3*nodes[support['node']][0]+component]=1;constraints.append(row)
    springs={}
    for joint in scene['connections']:
        for component in range(3):
            if not joint['dof_mask'] & (1<<component):
                continue
            row=np.zeros(n);row[3*nodes[joint['node_b']][0]+component]=1;row[3*nodes[joint['node_a']][0]+component]=-1
            if joint['kind']=='elastic':
                stiffness=joint['stiffness'][component];k+=stiffness*np.outer(row,row)
                springs[joint['id']]=(row,stiffness)
            else:
                constraints.append(row)
    a=np.array(constraints);_,singular,vh=np.linalg.svd(a,full_matrices=True)
    rank=np.count_nonzero(singular>1e-10);z=vh[rank:].T
    kr,mr=z.T@k@z,z.T@mass@z
    u=z@np.linalg.solve(kr,z.T@force)
    chol=np.linalg.cholesky(mr);inv=np.linalg.solve(chol.T,np.eye(len(mr)))
    eigen,vectors=np.linalg.eigh(inv.T@kr@inv);phi=z@inv@vectors
    return dict(k=k,mass=mass,force=force,u=u,reactions=k@u-force,phi=phi,eigen=eigen,
        free=np.arange(n),frequencies=np.sqrt(eigen)/(2*np.pi),nullspace=z,
        end_forces={mid:kl@t@u[ix] for mid,(ix,t,kl) in elements.items()},
        springs={mid:dict(rotation=float(row@u),moment=float(stiffness*(row@u)),energy=float(.5*stiffness*(row@u)**2))
                 for mid,(row,stiffness) in springs.items()})


def native_expansion(base,scene):
    """Copy the published basis map, not its physical operators, for comparison."""
    indices={v['id']:i for i,v in enumerate(scene['nodes'])}
    expansion=np.zeros((len(scene['nodes'])*3,base['free_coordinates']))
    for entry,terms in zip(base['full_order'],base['expansion']):
        row=3*indices[entry['id']]+entry['component']
        for column,value in terms:
            expansion[row,int(column)]=value
    return expansion
