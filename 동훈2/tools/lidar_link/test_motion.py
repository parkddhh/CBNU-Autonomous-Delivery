import unittest
import numpy as np
from tracking import Tracker,interpolate
from scipy.spatial.transform import Rotation


class Tests(unittest.TestCase):
    def test_turn_mount_and_fixed_edge(self):
        tracker=Tracker()
        mount=np.eye(4)
        mount[:3,3]=[2.389,.008,1.622]
        for i in range(11):
            poses=[]
            for j in (i-.25,i+.25):
                p=np.eye(4)
                p[:3,:3]=Rotation.from_euler('z',j*.04).as_matrix()
                p[0,3]=j*.13
                poses.append((int(j*1e8),p))
            w=interpolate(poses,i*10**8)@mount
            center=[15+.1*i,6.,0.]
            point=w[:3,:3].T@(center-w[:3,3])
            box=dict(xyz=point,size=[6-.2*i,.12,.7],yaw=-i*.04,kind='obstacle')
            tracks,stop=tracker.update(i*.1,w,[box])
            if i>=2:self.assertFalse(stop)
        o,=tracks
        self.assertEqual(o.motion.label,'partial surface')
        c,yaw,l,b=o.motion.envelope(o)
        np.testing.assert_allclose(c,[15,6],atol=.001)
        self.assertAlmostEqual(yaw,0)
        self.assertAlmostEqual(l,6.6)
        self.assertGreaterEqual(b,1.4)

    def test_moving_and_unresolved(self):
        for changes in ([0,.2,.4,.6,.8],[0,0,0,0,.9]):
            tr=Tracker()
            for i,x in enumerate(changes):
                tracks,stop=tr.update(i*.1,np.eye(4),[
                    dict(xyz=[10+x,3.,0.],size=[5,.12,.5],yaw=0.,kind='obstacle')])
            self.assertTrue(stop)
            self.assertEqual(tracks[0].motion.label,'moving' if changes[1] else 'uncertain')
