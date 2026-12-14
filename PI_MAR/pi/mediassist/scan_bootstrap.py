"""Bounded, stationary LiDAR search. Proposes an AMCL seed, never motion or READY."""
import math
import time
import json
import os
from pathlib import Path
from .footprint import body_clear
from .localization import angle


def prior_pose(path, identity):
    try:
        path = Path(path)
        if path.is_symlink() or path.stat().st_size > 2048:
            return
        item = json.loads(path.read_text(encoding='utf-8'))
        if item['identity'] != identity or not 0 <= time.time()-item['at'] <= 86400:
            return
        pose = item['pose']
        if all(type(pose[k]) in (int, float) and math.isfinite(pose[k]) for k in ('x_m','y_m','yaw_rad')):
            return pose
    except (OSError, ValueError, TypeError, KeyError):
        return


def save_prior(path, identity, pose):
    path = Path(path)
    tmp = path.with_suffix('.tmp')
    try:
        with tmp.open('x', encoding='utf-8') as out:
            tmp.chmod(0o600)
            json.dump(dict(identity=identity, at=time.time(), pose=pose), out, allow_nan=False)
        os.replace(tmp, path)
    except (OSError, ValueError):
        return False
    return True


def close_pose(a,b,xy=.10,yaw=.14):
    return (math.hypot(a['x_m']-b['x_m'],a['y_m']-b['y_m']) <= xy
            and abs(angle(a['yaw_rad']-b['yaw_rad'])) <= yaw)


class ScanSearch:
    """Compare independent hypotheses including different headings in the same room."""
    def __init__(self, matcher, extent):
        import numpy as np
        from .frontier_mapping import squared_distances
        self.w,self.h,self.r=matcher.w,matcher.h,matcher.r
        self.origin=matcher.origin
        self.extent=extent
        if self.w*self.h>300000 or not .01<=self.r<=.10:
            raise ValueError('SCAN_SEARCH_UNAVAILABLE')
        self.grid=dict(width=self.w,height=self.h,resolution=self.r,origin=self.origin,data=matcher.cells)
        self.cells=np.asarray(matcher.cells,dtype=np.int16).reshape(self.h,self.w)
        occupied=self.cells>=65
        if not occupied.any():raise ValueError('SCAN_INSUFFICIENT')
        dist=getattr(matcher,'distance_field',None)
        if dist is None:
            dist=squared_distances(occupied.ravel(),self.w,self.h,boundary=False)
        self.dist=np.sqrt(np.asarray(dist,dtype=np.float32)).reshape(self.h,self.w)*self.r
        stride=max(1,round(.075/self.r))
        self.stride=stride
        free=(self.cells>=0)&(self.cells<25)&(self.dist>=min(extent.values())-.055)
        y,x=np.nonzero(free[::stride,::stride])
        if len(x)>6000 or len(x)<2:raise ValueError('SCAN_SEARCH_UNAVAILABLE')
        self.centres=np.column_stack((x,y)).astype(np.int32)*stride
        self.likelihood=np.exp(-.5*(self.dist/.065)**2)
        self.likelihood[self.cells<0]=0
        # A full map-width/height zero border lets each hypothesis use a
        # single flat lookup, with exactly zero contribution outside the map.
        # Clip offsets first so neither negative indices nor row wrap can
        # make an out-of-bounds beam match a wall on the opposite edge.
        self.padded=np.pad(self.likelihood,((self.h,self.h),(self.w,self.w))).ravel()
        self.pitch=3*self.w
        u,v=self.centres.T
        self.bases=((v+self.h)*self.pitch+u+self.w)[:,None]

    def _coarse(self,x,y):
        import numpy as np
        delta=y.clip(-self.h,self.h)*self.pitch+x.clip(-self.w,self.w)
        scores=np.empty((len(delta),len(self.centres)),dtype=np.float32)
        # Bound peak memory to one orientation, even on a 6000-centre map.
        for i,offsets in enumerate(delta):
            scores[i]=self.padded[self.bases+offsets].mean(axis=-1)
        return scores

    def _pose(self,c):
        u,v,a=c; ox,oy,yaw=self.origin
        x,y=(u+.5)*self.r,(v+.5)*self.r
        return dict(x_m=float(ox+x*math.cos(yaw)-y*math.sin(yaw)),
                    y_m=float(oy+x*math.sin(yaw)+y*math.cos(yaw)),yaw_rad=angle(a+yaw))

    def _offsets(self,pts,angles):
        import numpy as np
        c,s=np.cos(angles)[:,None]/self.r,np.sin(angles)[:,None]/self.r
        return np.rint(c*pts[:,0]-s*pts[:,1]).astype(np.int32),np.rint(s*pts[:,0]+c*pts[:,1]).astype(np.int32)

    def _score(self,x,y):
        import numpy as np
        valid=(x>=0)&(x<self.w)&(y>=0)&(y<self.h)
        return (valid*self.likelihood[y.clip(0,self.h-1),x.clip(0,self.w-1)]).mean(axis=-1)

    def _refine(self,starts,pts,radius,angle_step):
        import numpy as np
        grid=np.arange(-radius,radius+1)
        dx,dy=np.meshgrid(grid,grid)
        u=starts[:,0,None]+dx.ravel()
        v=starts[:,1,None]+dy.ravel()
        headings=starts[:,2,None]+np.arange(-3,4)*math.radians(angle_step)
        # Rotate each scan once per heading. Broadcast the translations while
        # retaining the original (dy, dx, heading) order for tied scores.
        x,y=self._offsets(pts,headings.ravel())
        shape=(len(starts),1,headings.shape[1],len(pts))
        sx=x.reshape(shape)+u.astype(np.int32)[:,:,None,None]
        sy=y.reshape(shape)+v.astype(np.int32)[:,:,None,None]
        # A refinement can straddle a map edge. Clip the absolute cell to
        # the zero border, never to an occupied cell inside the map.
        idx=(sy.clip(-1,self.h)+self.h)*self.pitch+sx.clip(-1,self.w)+self.w
        scores=self.padded[idx].mean(axis=-1)
        best=scores.reshape(len(starts),-1).argmax(axis=1)
        shift,rot=divmod(best,headings.shape[1])
        i=np.arange(len(starts))
        return np.column_stack((u[i,shift],v[i,shift],headings[i,rot]))

    def _visibility(self,candidates,pts,laser):
        # Reject endpoint matches that require beams to pass through a nearer wall.
        import numpy as np
        x,y=self._offsets(pts,candidates[:,2])
        sx,sy=self._offsets(np.asarray([laser]),candidates[:,2])
        x0,y0=candidates[:,0,None].astype(int),candidates[:,1,None].astype(int)
        score=self._score(x+x0,y+y0)
        lengths=np.hypot(x-sx,y-sy)
        steps=np.arange(1,min(1200,int(lengths.max())+1),dtype=np.float32)
        frac=steps/np.maximum(1.,lengths[...,None])
        u=np.rint((x0+sx)[...,None]+frac*(x-sx)[...,None]).astype(int)
        v=np.rint((y0+sy)[...,None]+frac*(y-sy)[...,None]).astype(int)
        cells=self.cells[v.clip(0,self.h-1),u.clip(0,self.w-1)]
        blocked=((cells<0)|(cells>=65)) & (steps<lengths[...,None]-.055/self.r)
        return score-.65*blocked.any(axis=2).mean(axis=1)

    def propose(self,points,laser=(0.,0.),prior=None):
        import numpy as np
        pts=np.asarray(points,dtype=float)
        if (pts.ndim!=2 or pts.shape[1]!=2 or len(pts)<40 or not np.isfinite(pts).all()
                or np.abs(pts).max()>15):return dict(reason='SCAN_INSUFFICIENT')
        bearings=np.arctan2(pts[:,1]-laser[1],pts[:,0]-laser[0])
        if len(np.unique(np.floor(bearings*6/math.pi).astype(int)%12))<9:
            return dict(reason='SCAN_INSUFFICIENT')
        pts=pts[np.linspace(0,len(pts)-1,min(len(pts),112),dtype=int)]
        angles=np.arange(72)*math.pi/36
        x,y=self._offsets(pts[::2],angles)
        scores=self._coarse(x,y)
        xx,yy=self.centres.T
        selected=[]
        cached=None
        if prior:
            ox,oy,a=self.origin
            dx,dy=prior['x_m']-ox,prior['y_m']-oy
            u=math.floor((dx*math.cos(a)+dy*math.sin(a))/self.r)
            v=math.floor((-dx*math.sin(a)+dy*math.cos(a))/self.r)
            if 0<=u<self.w and 0<=v<self.h:cached=(u,v,angle(prior['yaw_rad']-a))
        # Never let a prior suppress a stronger candidate, or displace a
        # competitor from a similar room. It can only add a hypothesis.
        flat=scores.ravel()
        top=np.argpartition(-flat,min(len(flat)-1,511))[:512]
        for k in top[np.argsort(-flat[top])]:
            i,j=divmod(int(k),len(xx))
            u,v,a=int(xx[j]),int(yy[j]),angles[i]
            if any(math.hypot(u-x0,v-y0)*self.r<.115 and abs(angle(a-a0))<.16 for x0,y0,a0 in selected):continue
            selected.append((u,v,a))
            if len(selected)>=20:break
        if cached is not None:selected.append(cached)
        fine=self._refine(np.asarray(selected),pts,max(1,math.ceil(self.stride/2)),1.)
        fine=self._refine(fine,pts,1,.25)
        scores=self._visibility(fine,pts,laser)
        winner=None
        for i in np.argsort(-scores):
            p=self._pose(fine[i])
            if not body_clear(self.grid,p,self.extent)['clear']:continue
            if winner is None:
                winner=p; best=float(scores[i])
            elif not close_pose(winner,p,.18,.26):
                gap=best-float(scores[i])
                break
        else:gap=0.
        if winner is None:return dict(reason='SCAN_INSUFFICIENT')
        result=dict(score=round(best,3),gap=round(gap,3))
        if best<.76:return dict(result,reason='SCAN_INSUFFICIENT')
        if gap<.09:return dict(result,reason='SCAN_AMBIGUOUS')
        return dict(result,reason='SCAN_UNIQUE',pose=winner,
                    prior_matched=bool(prior and close_pose(prior,winner)))


class BootstrapSearch:
    """Bounded background search. Two different scans must agree in the current revision."""
    def __init__(self, path, identity):
        from concurrent.futures import ThreadPoolExecutor
        self.pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='mar-lidar-search')
        self.path,self.identity=path,identity
        self.cached=prior_pose(path,identity)
        self.last_saved=-math.inf
        self.matcher=None
        self.reset()

    def reset(self):
        if getattr(self,'future',None) is not None:self.future.cancel()
        self.future=None
        self.first=None
        self.result=None
        self.stamp=-math.inf
        self.retry_at=0.
        self.reason='SCAN_SEARCH'
        self.attempts=0

    def remember(self,now,pose):
        if now-self.last_saved<2.:return
        self.last_saved=now
        if save_prior(self.path,self.identity,pose):self.cached=pose.copy()

    def _search(self,matcher,extent,points,laser,prior):
        if matcher is not self.matcher:
            self.search=ScanSearch(matcher,extent)
            self.matcher=matcher
        return self.search.propose(points,laser,prior)

    def update(self,now,stamp,matcher,extent,points,laser):
        if self.future is not None:
            if not self.future.done():return
            future,self.future=self.future,None
            try:
                self.result=future.result()
            except (ImportError,ValueError,RuntimeError,ArithmeticError,IndexError,MemoryError) as exc:
                self.reason='SCAN_SEARCH_UNAVAILABLE'
                self.retry_at=math.inf
                return
            self.result['search_to_poll_ms']=round((now-self.started)*1000)
            self.result['scan_attempt']=self.attempts
            if now-self.started>3.:
                self.first=None;self.reason='SCAN_INSUFFICIENT'
            elif self.result.get('pose'):
                if (self.first and now-self.first[0]<=3. and
                        close_pose(self.first[1],self.result['pose'],.065,.09)):
                    self.reason='SCAN_UNIQUE'
                    return self.result['pose']
                self.first=(self.started,self.result['pose'])
                # Alternating aliases must not keep the CPU searching forever.
                if self.attempts>=5:
                    self.first=None;self.reason='SCAN_AMBIGUOUS';self.retry_at=math.inf
                    return
            else:
                self.reason=self.result['reason']
                self.first=None
            if self.first is None:
                # A transient obstruction should not add a fixed two seconds
                # on the first retry. Keep the existing four-failure budget.
                self.retry_at=now+(.4,1.,2.)[self.attempts-1] if self.attempts<4 else math.inf
        if now<self.retry_at or stamp<=self.stamp:return
        self.stamp=stamp;self.started=now;self.reason='SCAN_SEARCH';self.attempts+=1
        self.future=self.pool.submit(self._search,matcher,extent,points,laser,self.cached)

    def close(self):
        self.reset()
        self.pool.shutdown(wait=False,cancel_futures=True)
