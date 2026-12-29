"""Read-only causal loop worker. This module has no access to the truth labels."""
from collections import deque
import math
from time import perf_counter
import numpy as np

from keyframes import inv,errors
from scan_context import Database,descriptor
from register import Submaps,align,initialize,valid_transform


def result_fields(a):
    e,_,te,_ = a.observability()
    return dict(matrix=a.matrix.tolist(),overlap=a.overlap,rmse=a.rmse,plane_rmse=a.plane_rmse,
                count=a.count,iterations=a.iterations,converged=a.converged,
                eigen=e.tolist(),translation_eigen=te.tolist(),geometry_ratio=float(e[0]/max(e[-1],1e-9)),
                rank=a.rank_score)


class Detector:
    def __init__(self,frames,config,ablate=False):
        self.frames = frames
        self.s = config['scan']
        self.r = config['registration']
        self.g = config['gates']
        self.db = Database(self.s)
        self.raw_db = Database({k:v for k,v in self.s.items() if k not in ('position_weight','heading_weight')}) if ablate else None
        self.maps = Submaps(frames,self.r)
        self.ablate = ablate
        self.nearby = deque()
        self.last_epoch = None
        self.emitted = set()

    def register(self, i, j, score, heading, columns):
        reg_start = perf_counter()
        q,target = self.frames[j],self.frames[i]
        g,r = self.g,self.r
        source = self.maps.cloud(j,r['query'],j)
        ref = self.maps.cloud(i,r['history'],i+r['history']//2 if i+r['history']//2<j else j-1)
        odom = initialize(target,q,heading,'odometry')
        sc = initialize(target,q,heading,'scan')
        combined = initialize(target,q,heading,'combined')
        seed = {'odometry':odom,'scan':sc,'combined':combined,
                'adaptive':combined if np.linalg.norm(odom[:3,3]) < 2.7 else sc}[r['initial_mode']]
        icp = align(source,ref,seed,'icp',r['gate'],r['iterations']) if self.ablate else None
        plane = align(source,ref,seed,'plane',r['gate'],r['iterations']) if self.ablate else None
        alignment = align(source,ref,seed,'gicp',r['gate'],r['iterations'])
        alt = None
        if r['multistart'] and (alignment is None or alignment.overlap < .72 or alignment.rmse > .13):
            seed2 = sc if np.linalg.norm(seed[:3,3])>.4 else combined
            if np.linalg.norm(seed2[:3,3]-seed[:3,3])>.28:
                alt = align(source,ref,seed2,'gicp',r['gate'],r['iterations'])
        if alt is not None and (alignment is None or alt.rank_score<alignment.rank_score):
            alignment,alt = alt,alignment
        candidate = dict(i=i,j=j,descriptor=score,columns=columns,heading=heading,icp=None if icp is None else result_fields(icp),
                         plane=None if plane is None else result_fields(plane),gicp=None,ambiguity=False,cycle=None,odom_delta=None,
                         continuity=None,rank=None)
        if alignment is None:
            candidate.update(level='LC-C',reason='registration_failed',ms=(perf_counter()-reg_start)*1000)
            return candidate,None
        candidate['gicp'] = result_fields(alignment)
        eig,eigvec,teig,_ = alignment.observability()
        metrics = candidate['gicp']
        candidate['rank'] = alignment.rank_score + .24*score
        candidate['odom_delta'],candidate['odom_angle'] = errors(odom,alignment.matrix)
        # Look for comparable solutions along the weakest translation axis.
        preliminary = (alignment.count>=g['count'] and alignment.overlap>=g['overlap'] and alignment.rmse<=g['rmse']
                       and alignment.plane_rmse<=g['plane_rmse'] and (alignment.converged or alignment.rmse<.122))
        weak = metrics['geometry_ratio']<g['geometry_ratio'] or teig[0]<g['translation_eig']
        if preliminary and r['multistart'] and weak and alt is None:
            _,_,_,v = alignment.observability()
            perturbed = alignment.matrix.copy()
            perturbed[:3,3] += .83*v[:,0]
            alt = align(source,ref,perturbed,'gicp',r['gate'],r['iterations'])
        if alt is not None:
            d,a = errors(alignment.matrix,alt.matrix)
            candidate['alt'] = [d,a,float(alt.rank_score-alignment.rank_score)]
            candidate['ambiguity'] = abs(alt.rank_score-alignment.rank_score)<g['ambiguity_margin'] and (
                 d>g['ambiguous_pose_m'] or a>8.)
        if score>g['descriptor'] or columns<g['columns']:
            level,reason = 'LC-C','descriptor'
        elif not preliminary:
            level,reason = 'LC-C','registration_quality'
        elif candidate['ambiguity']:
            level,reason = 'LC-C','multiple_solutions'
        elif np.linalg.norm(alignment.matrix[:3,3])>g.get('max_loop_distance',float('inf')):
            level,reason = 'LC-C','too_far_in_registered_frame'
        elif candidate['odom_angle']>g.get('max_odom_angle',180.):
            level,reason = 'LC-C','odometry_rotation_disagreement'
        elif candidate['odom_delta']>g['max_odom_delta']:
            level,reason = 'LC-C','longitudinal_disagreement'
        elif weak:
            level,reason = 'LC-B','weak_geometry'
        else:
            reverse = align(ref,source,inv(alignment.matrix),'gicp',r['gate'],r['iterations'])
            cycle = errors(np.eye(4),alignment.matrix@reverse.matrix) if reverse is not None else (None,None)
            candidate['cycle'] = list(cycle)
            if cycle[0] is None or cycle[0]>g['cycle_m'] or cycle[1]>g['cycle_deg']:
                level,reason = 'LC-C','inverse_consistency'
            else:
                correction = target.lidar@alignment.matrix@inv(q.lidar)
                neighbors = []
                for tj,ti,older,prior in self.nearby:
                    if tj < q.ns and abs(ti-target.ns)*1e-9<=g['neighbor_s']:
                        # Compare corrections at the current query origin to remove choice of world origin.
                        neighbors.append(errors(prior@q.lidar,correction@q.lidar))
                candidate['continuity'] = min(neighbors,key=lambda x:x[0]+.02*x[1],default=None)
                if any(d<=g['consistency_m'] and a<=g['consistency_deg'] for d,a in neighbors):
                    level,reason = 'LC-A','accepted'
                else:
                    level,reason = 'LC-D','pending_adjacent_confirmation'
                self.nearby.append((q.ns,target.ns,i,correction))
        candidate.update(level=level,reason=reason,ms=(perf_counter()-reg_start)*1000)
        return candidate,alignment

    def step(self,j):
        start=perf_counter()
        q=self.frames[j]
        if j and (q.id<=self.frames[j-1].id or q.epoch<self.frames[j-1].epoch
                  or (q.epoch==self.frames[j-1].epoch and q.ns<=self.frames[j-1].ns)):
            raise ValueError('out of sequence keyframe')
        if self.last_epoch!=q.epoch:
            self.nearby.clear()
            self.last_epoch=q.epoch
        while self.nearby and (q.ns-self.nearby[0][0])*1e-9>self.g['neighbor_s']:
            self.nearby.popleft()
        mat=descriptor(q,self.s['rings'],self.s['sectors'],self.s['radius'],self.s['leveled'])
        desc_end=perf_counter()
        raw=self.db.query(q,mat)
        ranked=[(self.db.indices[i],score,theta,cols) for i,score,theta,cols in raw]
        raw_ranked=[(self.raw_db.indices[i],score,theta,cols) for i,score,theta,cols in self.raw_db.query(q,mat)] if self.raw_db else ranked
        past=[self.db.indices[i] for i,f in enumerate(self.db.records) if q.ns-f.ns>=self.s['gap_s']*1e9]
        distance=sorted(((i,float(np.linalg.norm(self.frames[i].lidar[:3,3]-q.lidar[:3,3]))) for i in past),
                        key=lambda x:x[1])[:10] if self.ablate else []
        search_end=perf_counter()
        selected=[]
        for i,score,theta,cols in ranked:
            if score>self.r['max_descriptor']:
                continue
            if any(abs(self.frames[i].ns-self.frames[k].ns)<2.0e9 for k,_,_ in selected):
                continue
            candidate,a=self.register(i,j,score,theta,cols)
            selected.append((i,candidate,a))
            if len(selected)>=self.r['budget']:
                break
        results=sorted(selected,key=lambda x:math.inf if x[1]['rank'] is None else x[1]['rank'])
        strong = [(i,c,a) for i,c,a in results if c['level']=='LC-A']
        if len(strong)>1:
            i,c,a=strong[0]
            for k,alternative,b in strong[1:]:
                if (abs(self.frames[i].ns-self.frames[k].ns)>8.e9
                     and alternative['rank']-c['rank']<self.g['ambiguity_margin']
                     and np.linalg.norm(self.frames[i].lidar[:3,3]-self.frames[k].lidar[:3,3])>1.8):
                    c.update(level='LC-C',reason='aliased_historical_places')
                    alternative.update(level='LC-C',reason='aliased_historical_places')
        edges=[]
        for i,c,a in results:
            if c['level']=='LC-A':
                edge=self.edge(i,j,c,a)
                if edge is not None:
                    edges.append(edge)
                    break
        weak=next(((i,c,a) for i,c,a in results if c['level']=='LC-B'),None)
        if weak is not None and not edges:
            i,c,a=weak
            edge=self.edge(i,j,c,a)
            if edge is not None:
                edges.append(edge)
        self.db.insert(q,mat,j)
        if self.raw_db:
            self.raw_db.insert(q,mat,j)
        return (dict(q=j,ranked=ranked,raw_ranked=raw_ranked,distance=distance,candidates=[c for i,c,a in results],
                     descriptor_ms=(desc_end-start)*1000,retrieval_ms=(search_end-desc_end)*1000,
                     total_ms=(perf_counter()-start)*1000,database_size=len(self.db.records)),edges)

    def edge(self,i,j,row,a):
        from scipy.spatial.transform import Rotation
        f,q=self.frames[i],self.frames[j]
        pair=(f.epoch,f.id,q.id)
        if pair in self.emitted or f.id==q.id or f.ns>=q.ns or f.epoch!=q.epoch or not valid_transform(a.matrix):
            return None
        if not np.isfinite(a.info).all() or np.linalg.eigvalsh(a.info)[0]<-1e-6:
            return None
        self.emitted.add(pair)
        eig,basis,_,_=a.observability()
        mask=eig<max(eig[-1]*self.g['geometry_ratio'],self.g['translation_eig'])
        weak_basis = np.diag([1,1,1,1/3,1/3,1/3]) @ basis[:,mask]
        if not weak_basis.size and row['level']=='LC-B':
            _,_,_,t_basis=a.observability()
            weak_basis=np.r_[t_basis[:,0],np.zeros(3)].reshape(6,1)
        return dict(history_index=i,query_index=j,source_keyframe_id=q.id,target_keyframe_id=f.id,
                    source_timestamp=q.ns,target_timestamp=f.ns,map_epoch=f.epoch,
                    relative_translation=a.matrix[:3,3].tolist(),
                    relative_quaternion=Rotation.from_matrix(a.matrix[:3,:3]).as_quat().tolist(),
                    information_matrix_6x6=a.info.tolist(),weak_direction_basis=weak_basis.T.tolist(),
                    descriptor_distance=row['descriptor'],registration_error=a.rmse,overlap_ratio=a.overlap,
                    geometry_score=row['gicp']['geometry_ratio'],motion_quality=None,constraint_level=row['level'],
                    accepted=row['level']=='LC-A',reject_reason='' if row['level']=='LC-A' else row['reason'])
