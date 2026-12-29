"""Causal Scan Context retrieval. The reported shift rotates query into history."""
import numpy as np
from keyframes import yaw


def descriptor(frame, rings, sectors, radius, leveled):
    p = frame.cloud @ frame.level.T if leveled else frame.cloud
    r = np.hypot(p[:,0],p[:,1])
    valid = (r >= .45)&(r < radius)&(np.abs(p[:,2])<4.)
    p, r = p[valid], r[valid]
    ir = np.minimum((r*rings/radius).astype(np.int32), rings-1)
    angle = np.arctan2(p[:,1],p[:,0]) % (2*np.pi)
    ic = np.minimum((angle*sectors/(2*np.pi)).astype(np.int32), sectors-1)
    result = np.zeros((rings,sectors),np.float32)
    np.maximum.at(result, (ir,ic), np.clip(p[:,2]+1.0,.05,4.5))
    return result


def normalized(d):
    n = np.linalg.norm(d,axis=0)
    return d/np.where(n>0,n,1), n>0


class Database:
    def __init__(self, settings):
        self.settings = settings
        self.records = []
        self.keys = []
        self.descs = []
        self.columns = []
        self.epoch = None
        self.shifts = (np.arange(settings['sectors'])[:,None]*-1
                       + np.arange(settings['sectors'])[None,:]) % settings['sectors']

    def query(self, key, mat, shortlist=None):
        """Return (history index, cosine distance, shift angle, shared columns)."""
        if key.epoch != self.epoch or not self.records:
            return []
        span = self.settings['gap_s']*1_000_000_000
        past = np.searchsorted([x.ns for x in self.records],key.ns-span,side='right')
        if not past:
            return []
        n, active = normalized(mat)
        ring_key = mat.mean(axis=1)
        distance = np.linalg.norm(np.asarray(self.keys[:past])-ring_key,axis=1)
        pool = min(past,shortlist or self.settings['pool'])
        ids = np.argsort(distance,kind='stable')[:pool]
        weight = self.settings.get('position_weight',0.)
        if weight:
            local = np.array([x.lidar[:3,3] for x in self.records[:past]])
            spatial = np.linalg.norm(local-key.lidar[:3,3],axis=1)
            ids = np.union1d(ids,np.argsort(spatial,kind='stable')[:10])
        q = n[:,self.shifts].transpose(1,0,2)
        q_active = active[self.shifts]
        history = np.asarray([self.descs[i] for i in ids])
        both = np.asarray([self.columns[i] for i in ids])[:,None,:] & q_active
        common = both.sum(axis=-1)
        dot = np.einsum('krc,src->ksc',history,q,optimize=False)
        cost = 1-np.sum(dot,axis=-1)/np.maximum(1,common)
        # Prevent sparse bin coincidences from dominating circular alignment.
        cost += .12*(1-common/np.maximum(1,np.maximum(
            np.asarray([self.columns[i] for i in ids]).sum(axis=1)[:,None],active.sum())))
        cost[common<5] = np.inf
        penalty = np.zeros_like(cost)
        if weight:
            scale = self.settings.get('position_scale',3.)
            penalty += weight*(spatial[ids,None]/(spatial[ids,None]+scale))
        heading_weight = self.settings.get('heading_weight',0.)
        if heading_weight:
            heading = yaw(key.lidar)-np.array([yaw(self.records[i].lidar) for i in ids])
            shift = np.arange(self.settings['sectors'])*2*np.pi/self.settings['sectors']
            penalty += heading_weight*(1-np.cos(heading[:,None]-shift[None,:]))/2
        best = np.argmin(cost+penalty,axis=1)
        ranked = [(int(i),float(cost[k,s]),float(s*2*np.pi/self.settings['sectors']),int(common[k,s]))
                  for k,(i,s) in enumerate(zip(ids,best)) if np.isfinite(cost[k,s])]
        priors={int(i):float(penalty[k,s]) for k,(i,s) in enumerate(zip(ids,best))}
        ranked.sort(key=lambda x:(x[1]+priors[x[0]],x[0]))
        return ranked

    def insert(self,key,mat,index):
        if key.epoch != self.epoch:
            self.records.clear()
            self.keys.clear()
            self.descs.clear()
            self.columns.clear()
            self.indices = []
            self.epoch = key.epoch
        norm, active = normalized(mat)
        self.records.append(key)
        self.indices.append(index)
        self.keys.append(mat.mean(axis=1))
        self.descs.append(norm)
        self.columns.append(active)
        cap = self.settings.get('max_history',2048)
        if len(self.records)>cap:
            for items in (self.records,self.keys,self.descs,self.columns,self.indices):
                items.pop(0)
