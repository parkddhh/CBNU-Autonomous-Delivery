"""Offline regression tests. No ROS command publisher."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from tracking import interpolate,Tracker

def cone(x,y=0.):
    return dict(kind='cone?',xyz=[x,y,-1.4],size=[.4,.4,.7])

class Checks(unittest.TestCase):
    def test_rotation(self):
        a=np.eye(4)
        b=np.eye(4);b[:3,3]=[1,2,0]
        b[:3,:3]=Rotation.from_euler('z',90,degrees=True).as_matrix()
        w=interpolate([(0,a),(80_000_000,b)],40_000_000)
        np.testing.assert_allclose(w@[1.,0,0,1],[.5+2**-.5,1+2**-.5,0,1])
        with self.assertRaises(ValueError):interpolate([(0,a),(110_000_000,b)],50_000_000)
        with self.assertRaises(ValueError):interpolate([(0,a)],1)

    def test_static(self):
        tr=Tracker()
        for i in range(6):
            w=np.eye(4);w[0,3]=.12*i
            tracks,stop=tr.update(i*.11,w,[cone(18-i*.12)] if i<3 else [])
        self.assertFalse(stop)
        self.assertEqual(len(tracks),1)
        self.assertAlmostEqual(tracks[0].xyz[0],18)
        self.assertEqual(tracks[0].uid,1)
        self.assertGreaterEqual(tracks[0].size,1.4)
        self.assertTrue(tr.update(.83,w,[])[1])
        with self.assertRaises(ValueError):tr.update(.83,w,[])

    def test_false_and_vehicle(self):
        t=Tracker()
        for i in range(3):t.update(i*.1,np.eye(4),[])
        self.assertFalse(t.update(.3,np.eye(4),[cone(20)])[0])
        self.assertFalse(t.update(.4,np.eye(4),[])[0])
        self.assertTrue(t.update(.5,np.eye(4),[dict(cone(14),kind='vehicle?')])[1])

    def test_braking(self):
        tr=Tracker()
        for i in range(3):
            w=np.eye(4);w[0,3]=i*.14
            _,stop=tr.update(i*.1,w,[cone(4-i*.14)])
        self.assertIn('inside braking reserve',stop)

    def test_static_moving_candidate(self):
        tr=Tracker()
        for i in range(5):
            _,stop=tr.update(i*.11,np.eye(4),[cone(18-.25*i)])
        self.assertIn('unverified dynamic target',stop)

if __name__=='__main__':unittest.main()
