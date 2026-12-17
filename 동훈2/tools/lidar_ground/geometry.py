"""Offline variant of tools/perception/detect.py for the height sweep."""
import cv2
import numpy as np
from scipy import ndimage as nd
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

MOUNT = np.array([2.389, .008, 1.622])
SENSOR_HEIGHT_ABOVE_ROAD_M = 1.88
DEFAULT_MAX_OBSTACLE_HEIGHT_M = 3.25
ROI = (-10., 32., -10., 10.)
CLUSTER_CELL_M = .08
cv2.setNumThreads(1)


def road_plane(xyz):
    road=None
    # Independent local pavement measurement in front of the truck.
    # Require broad, flat support on both sides before inferring whether
    # a return is at/below the road. Do not discard this collision box.
    x,y,z=xyz.T
    sample=xyz[(x>3)&(x<8)&(abs(y)<1.6)&(abs(z+SENSOR_HEIGHT_ABOVE_ROAD_M)<.12)]
    if len(sample)>200 and np.ptp(sample[:,0])>3 and np.ptp(sample[:,1])>2.5:
        A=np.column_stack((sample[:,:2],np.ones(len(sample))))
        fit=np.linalg.lstsq(A,sample[:,2],rcond=None)[0]
        if np.linalg.norm(fit[:2])<.06 and np.percentile(abs(A@fit-sample[:,2]),90)<.045:
            road=fit
    return road


def ground_heights(xyz, lateral=10, evidence=None):
    x,y,z = xyz.T
    # Truck body, mirrors and mounting hardware, relative to roof LiDAR.
    truck = (x > -4.65) & (x < 1.15) & (abs(y)<1.19)
    ok = ((x>=ROI[0]) & (x<ROI[1]) & (y>=-lateral) & (y<lateral) &
          (z > -5.) & (z < 2.5) & ~truck & np.isfinite(xyz).all(axis=1))
    p=xyz[ok]
    if len(p)<20:
        return np.empty((0,3)), np.empty(0)
    # One low sample per metre. Reject isolated pits, propagate local ground
    # through occluded cells while limiting the rise per metre of travel.
    ix,iy=np.floor(p[:,:2]-[ROI[0],-lateral]).astype(int).T
    low=np.full((42,2*lateral),np.inf)
    np.minimum.at(low,(ix,iy),p[:,2])
    xx,yy=np.indices(low.shape)
    dist=np.hypot(xx-9.5,yy-lateral+.5)
    prior=-SENSOR_HEIGHT_ABOVE_ROAD_M
    valid=(np.abs(low-prior)<(.22+.16*dist))
    low[~valid]=np.inf
    if not np.any(valid):
        return np.empty((0,3)), np.empty(0)
    filled=low[tuple(nd.distance_transform_edt(~valid,return_distances=False,return_indices=True))]
    floor=nd.median_filter(filled,3)
    for _ in range(4):
        floor=np.minimum(floor,nd.minimum_filter(floor,footprint=nd.generate_binary_structure(2,1))+.15)
    local=nd.map_coordinates(floor,(p[:,:2]-[ROI[0]+.5,-lateral+.5]).T,order=1,mode='nearest')
    if lateral==27:
        # Test points against a local incline independently of the
        # propagated floor. A continuous ramp spans several scan rings,
        # whereas a cone or vertical face lacks planar XY support.
        bins=ix*low.shape[1]+iy
        px,py,pz=p.T.astype(float)
        def window(values):
            grid=np.bincount(bins,weights=values,minlength=low.size).reshape(low.shape)
            return cv2.boxFilter(grid,-1,(3,3),normalize=False,borderType=cv2.BORDER_CONSTANT)
        count=window(np.ones(len(p)))
        def mean(v):return window(v)/np.maximum(count,1)
        mx,my,mz=map(mean,(px,py,pz))
        xxv,yyv,xy=mean(px*px)-mx*mx,mean(py*py)-my*my,mean(px*py)-mx*my
        xz,yz=mean(px*pz)-mx*mz,mean(py*pz)-my*mz
        det=xxv*yyv-xy*xy
        dx=(yyv*xz-xy*yz)/np.maximum(det,1e-6)
        dy=(xxv*yz-xy*xz)/np.maximum(det,1e-6)
        residual=mean(pz*pz)-mz*mz-dx*xz-dy*yz
        slope=np.hypot(dx,dy)
        ramp=(count>=35)&(det>.075)&(slope>.15)&(slope<.49)&(residual<.075**2)
        predicted=mz[ix,iy]+dx[ix,iy]*(px-mx[ix,iy])+dy[ix,iy]*(py-my[ix,iy])
        supported=ramp[ix,iy]&(abs(pz-predicted)<.10)&(abs(px)<24)&(abs(py)<12)
        # At the survey boundary test the nearest supported plane too.
        if np.any(ramp):
            distance,indices=nd.distance_transform_edt(~ramp,return_indices=True)
            u,v=indices[:,ix,iy]
            edge=mz[u,v]+dx[u,v]*(px-mx[u,v])+dy[u,v]*(py-my[u,v])
            adjacent=(~supported)&(distance[ix,iy]<=1.5)&(abs(pz-edge)<.09)
            local[adjacent]=np.maximum(local[adjacent],edge[adjacent]-.04)
        local[supported]=np.maximum(local[supported],predicted[supported]-.04)
        # Nearby ditches can propagate a low prior into a well-sampled lane.
        # Restore a measured floor only on dense, connected low returns that
        # agree with the road under the sensor. Never raise an isolated cell.
        counts=np.bincount(ix*low.shape[1]+iy,minlength=low.size).reshape(low.shape)
        supported=(counts>=24)&(abs(low-prior)<.10)
        votes=nd.convolve(supported.astype(np.uint8),np.ones((3,3),np.uint8),mode='constant')
        connected=nd.binary_propagation(supported&(dist<5)&(abs(yy-lateral+.5)<2),
                                       mask=supported)
        consensus=nd.median_filter(low,3)
        stable=connected&(votes>=6)&(abs(np.where(connected,low,0.)-consensus)<.06)
        bound=np.where(stable,np.minimum(low,consensus),-np.inf)
        local=np.maximum(local,bound[ix,iy])
        # The coarse grid can bridge a ditch and the road. Re-establish
        # support on a half-metre grid from independently fitted pavement.
        plane=road_plane(p)
        if plane is not None:
            u,v=np.floor((p[:,:2]-[ROI[0],-lateral])*2).astype(int).T
            predicted=p[:,0]*plane[0]+p[:,1]*plane[1]+plane[2]
            shape=(84,4*lateral)
            ids=u*shape[1]+v
            agreement=abs(p[:,2]-predicted)<.07
            good=np.bincount(ids[agreement],minlength=np.prod(shape)).reshape(shape)
            total=np.bincount(ids,minlength=np.prod(shape)).reshape(shape)
            road=(good>=6)&(good>=.65*total)
            sx,sy=np.indices(shape)
            seed=road&(sx>=26)&(sx<36)&(abs(sy-2*lateral)<3)
            paved=nd.binary_propagation(seed,mask=road)
            valid=paved[u,v]&(abs(p[:,0])<8)&(abs(p[:,1])<7)
            # At a gutter the same cell contains both the lane and a deep
            # drop. Exclude returns on the measured lane plane itself,
            # without removing the raised kerb or an object above it.
            lane=(abs(p[:,0])<8)&(abs(p[:,1])<7)&agreement
            local[lane]=np.maximum(local[lane],predicted[lane]-.04)
            local[valid]=np.maximum(local[valid],predicted[valid]-.04)
    h=p[:,2]-local
    if evidence is not None:
        # Ground returns, not the absence of a cluster, provide visibility.
        ground=p[(abs(h)<.12)&(p[:,0]>0)&(p[:,0]<15)&(abs(p[:,1])<10)]
        angle=np.degrees(np.arctan2(ground[:,1],ground[:,0]))
        sectors=np.floor((angle+90)/3).astype(int).clip(0,59)
        ranges=np.hypot(ground[:,0],ground[:,1])
        # Half-metre radial bins with support from multiple returns.
        bins=(ranges*2).astype(int).clip(0,31)
        counts=np.bincount(32*sectors+bins,minlength=60*32).reshape(60,32)
        evidence['ground']=[int(v) for v in (counts>=2).astype(np.int64)@(1<<np.arange(32,dtype=np.int64))]
    return p, h


def dbscan_labels(cells, grid_width, eps_m, min_samples):
    """Apply XY DBSCAN to occupied cells and return one label per original point."""
    keys, inverse = np.unique(cells[:, 0] * grid_width + cells[:, 1], return_inverse=True)
    xy = np.column_stack(np.divmod(keys, grid_width))
    pairs = cKDTree(xy).query_pairs(eps_m / CLUSTER_CELL_M + 1.e-9, output_type="ndarray")
    size = len(keys)
    # Each occupied cell counts as one sample, including itself.
    core = 1 + np.bincount(pairs.ravel(), minlength=size) >= min_samples
    adjacent_cores = pairs[core[pairs].all(axis=1)]
    graph = coo_matrix((np.ones(len(adjacent_cores), dtype=np.uint8),
                        (adjacent_cores[:, 0], adjacent_cores[:, 1])), shape=(size, size))
    _, components = connected_components(graph, directed=False)
    labels = np.where(core, components, size)
    boundaries = pairs[core[pairs].sum(axis=1) == 1]
    left_core = core[boundaries[:, 0]]
    border = np.where(left_core, boundaries[:, 1], boundaries[:, 0])
    neighbor = np.where(left_core, boundaries[:, 0], boundaries[:, 1])
    # Attach shared border cells deterministically without merging two core clusters.
    np.minimum.at(labels, border, components[neighbor])
    labels[labels == size] = -1
    return labels[inverse]


def euclidean_labels(cells, radius_m):
    """Connect occupied columns within a Euclidean radius, with no density gate."""
    xy, inverse = np.unique(cells, axis=0, return_inverse=True)
    pairs = cKDTree(xy).query_pairs(radius_m / CLUSTER_CELL_M + 1.e-9, output_type='ndarray')
    graph = coo_matrix((np.ones(len(pairs), dtype=np.uint8), (pairs[:, 0], pairs[:, 1])),
                       shape=(len(xy), len(xy)))
    _, labels = connected_components(graph, directed=False)
    return labels[inverse]


def detect(xyz, *, extended=False, evidence=None, minimum_height=.17, prepared=None,
           include_support=False, maximum_height=DEFAULT_MAX_OBSTACLE_HEIGHT_M, dbscan=None,
           euclidean_radius=None, grid_components=None):
    lateral=27 if extended else 10
    p, h = ground_heights(xyz, lateral, evidence) if prepared is None else prepared
    keep = (h > minimum_height) & (h < maximum_height)
    p, h = p[keep], h[keep]
    if not len(p):
        return []
    # 8 cm occupied columns, 24 cm connectivity. Use original points for bounds.
    road=road_plane(xyz) if extended else None
    cells=np.floor((p[:,:2]-[ROI[0],-lateral])/CLUSTER_CELL_M).astype(int)
    width = 25 * lateral + 1
    if euclidean_radius is not None:
        ids = euclidean_labels(cells, euclidean_radius)
        order = ids.argsort()
    elif dbscan is None:
        grid=np.zeros((526,width),np.uint8)
        grid[tuple(cells.T)]=1
        mask=cv2.dilate(grid,np.ones((3,3),np.uint8))
        _,labels=cv2.connectedComponents(mask,connectivity=8)
        ids=labels[tuple(cells.T)]
        if grid_components is not None:
            grid_components.append((p, cells, ids, (ROI[0], -lateral)))
        order=ids.argsort()
    else:
        ids = dbscan_labels(cells, width, *dbscan)
        kept = np.flatnonzero(ids >= 0)
        order = kept[ids[kept].argsort()]
    boxes=[]
    for group in np.split(order,np.flatnonzero(np.diff(ids[order]))+1):
        if len(group)<(2 if extended else 5):
            continue
        a=p[group]
        top=float(h[group].max())
        if top<.29 or h[group].min()>.85:
            continue
        (cx,cy),(length,width),yaw=cv2.minAreaRect(np.ascontiguousarray(a[:,:2],np.float32))
        if width>length:
            length,width,yaw=width,length,yaw+90
        # On a pole touching a kerb the low horizontal apron can rotate
        # the entire box. Fit the shaft only if independent height bands
        # agree and the apron itself is below detection height above road.
        if road is not None and top>2.9 and length<1.5 and abs(cx)<8:
            dz=a[:,2]-a[:,:2]@road[:2]-road[2]
            shaft=a[dz>=.29]
            if (len(shaft)>30 and np.ptp(shaft[:,2])>2.4
                    and np.linalg.norm(np.ptp(shaft[:,:2],axis=0))<.5):
                (cx,cy),(length,width),yaw=cv2.minAreaRect(np.ascontiguousarray(shaft[:,:2],np.float32))
                if width>length:length,width,yaw=width,length,yaw+90
        r=float(np.hypot(cx,cy))
        sparse=extended and r>=12 and len(group)<5
        if sparse:
            if len(group)<(3 if r<18 else 2) or not (.30<=top<=.95 and .035<=length<=.48):
                continue
        elif len(group)<5:
            continue
        if evidence is not None:
            # Retain measured columns even for long boundaries. No class
            # or bounding-box centre is used to establish occupancy.
            _,idx=np.unique(cells[group],axis=0,return_index=True)
            evidence['columns'].extend(a[idx].astype(float).round(3).tolist())
        if length>7.5 or width>3.3 or (length<.07 and not sparse):
            continue
        kind='obstacle'
        if .29<=top<=1.05 and length<=(.48 if extended else .70) and width<=.65:
            kind='cone?'
        elif 1.25<=length<=6.5 and .90<=top<=2.9 and len(group)>=22:
            kind='vehicle?'
        # Single-ring slices of a continuous bank have no vertical
        # support. Preserve them as occupied surface cells when neighbouring
        # raw returns extend the same level beyond both sides of the box.
        shelf=False
        if extended and kind!='vehicle?' and np.ptp(a[:,2])<.04 and length<1.:
            near=xyz[(abs(xyz[:,0]-cx)<1)&(abs(xyz[:,1]-cy)<1)&
                     (abs(xyz[:,2]-np.mean(a[:,2]))<.055)]
            if len(near)>=10 and np.linalg.norm(np.ptp(near[:,:2],axis=0))>1.1:
                shelf=True
                kind='obstacle'
        base=float(np.median(a[:,2]-h[group]))
        pavement=False
        if (road is not None and kind=='obstacle' and len(group)>=50 and
            r<8 and length>1.2 and abs(cy)>2.5):
            rel=a[:,2]-(a[:,:2]@road[:2]+road[2])
            pavement=bool(np.max(rel)<.10 and np.mean(abs(rel)<.12)>.25)
        if road is not None and kind=='cone?' and r<8 and abs(cy)>2.5:
            # A gutter can exaggerate the local height. Keep the return
            # as a solid obstacle if it is below cone height above the lane.
            if np.max(a[:,2]-a[:,:2]@road[:2]-road[2])<.26:
                kind='obstacle'
            # Check the raw neighbourhood, not just the elevated residuals.
            # A flat, well sampled patch cannot support the proposed cone
            # height. Preserve its footprint as a generic road-edge obstacle.
            near=xyz[(abs(xyz[:,0]-cx)<.45)&(abs(xyz[:,1]-cy)<.45)]
            if len(near)>=24 and np.ptp(near[:,0])>.4 and np.ptp(near[:,1])>.4:
                dz=near[:,2]-near[:,:2]@road[:2]-road[2]
                if np.max(dz)<.10 and np.mean(abs(dz)<.08)>.8:
                    pavement=True
                    kind='obstacle'
        boxes.append(dict(pavement=pavement,kind=kind,xyz=[cx,cy,base+top/2],size=[length,max(.08,width),top],
                          yaw=float(np.deg2rad(yaw)),points=len(group)))
        if include_support:
            boxes[-1]['cluster_xyz'] = a
        if shelf:
            boxes[-1]['surface_xyz']=a.tolist()
        if (road is not None and kind=='obstacle' and r<8 and abs(cy)>2.5
                and len(group)>=5 and np.ptp(a[:,2])<.27):
            rel=a[:,2]-a[:,:2]@road[:2]-road[2]
            if np.min(rel)>-.10 and np.max(rel)<.35:
                # Low, locally planar gutter/kerb returns. Preserve actual
                # occupied columns rather than the empty corners of a hull.
                _,indices=np.unique(cells[group],axis=0,return_index=True)
                boxes[-1]['surface_xyz']=a[indices].tolist()
    return boxes
