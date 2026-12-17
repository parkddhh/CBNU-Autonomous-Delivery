"""Flat-road sensitivity test. Uses the first measured firing block's downward rays.
The synthetic 0.68 m cone is an approximation, not a MORAI or a traffic safety test.
"""
import numpy as np
from detect import detect

class Rays:
    def __init__(self):
        a=np.load('validation/lidar_link/base.npz')['xyz'][0]
        block=a[:32].astype(float)
        self.slope=block[block[:,2]<0,2]/block[block[:,2]<0,0]
        phi=np.arange(len(a)//32)*(-2*np.pi/(len(a)//32))
        self.dirs=np.column_stack((np.cos(phi),np.sin(phi)))
        self.z0=1.86
        self.ground=-self.z0/self.slope
        self.flat=np.zeros((len(phi),len(self.slope),3),np.float32)
        self.flat[:,:,:2]=self.dirs[:,None,:]*self.ground[None,:,None]
        self.flat[:,:,2]=-self.z0

    def scan(self,center):
        # Intersect each ray with finite taper radius r(z) = 0.16 - 0.135*z/0.68.
        p=self.flat.copy()
        d=self.dirs
        cross=d[:,0]*center[1]-d[:,1]*center[0]
        dot=d@center
        idx=np.flatnonzero((dot>0)&(abs(cross)<.19))
        if len(idx):
            slope=self.slope[None,:]
            r0=.16-.135*self.z0/.68
            dr=-.135*slope/.68
            a=1-dr**2
            b=dot[idx,None]+r0*dr
            c=center@center-r0**2
            disc=b*b-a*c
            t=(b-np.sqrt(np.maximum(0,disc)))/a
            h=self.z0+t*slope
            i,j=np.where((disc>=0)&(h>=0)&(h<=.68))
            p[idx[i],j,:2]=d[idx[i]]*t[i,j,None]
            p[idx[i],j,2]=h[i,j]-self.z0
        return p.reshape(-1,3)

if __name__=='__main__':
    rays=Rays()
    for r in (5,10,15,20,25):
        hits=[]
        for offset in np.arange(-.5,.51,.05):
            center=np.array([r+offset,.04])
            objects=detect(rays.scan(center),extended=True)
            hits.append(any(o['kind']=='cone?' and np.linalg.norm(o['xyz'][:2]-center)<.5 for o in objects))
        print(r,sum(hits),len(hits))
