import unittest
from braking import measure


def synthetic(pedal):
    rows=[]
    for n in range(-40,151):
        t=n/50
        elapsed=max(0,min(2,t-.1))
        x=2*min(t,.1)+2*elapsed-.5*elapsed**2
        ns=10**12+n*20000000
        rows.extend([dict(topic='drive',stamp=ns,wall_ns=ns,t=t,accel=0,brake=pedal if n>=0 else 0),
                     dict(topic='ego',t=t,vx=2-elapsed,v=2-elapsed,x=x,y=0,stamp=ns,wall_ns=ns,
                          brake=pedal if n>=3 else 0)])
    return rows


class TestStop(unittest.TestCase):
    def test_measured(self):
        for pedal in (.3,1):
            r=measure(synthetic(pedal),7.2,pedal)
            self.assertAlmostEqual(r['mean_decel_mps2'],1)
            self.assertAlmostEqual(r['command_to_stop_m'],2.2,places=2)
            self.assertAlmostEqual(r['feedback_ms'],60)
            self.assertAlmostEqual(r['speed_drop_ms'],160)

    def test_reject(self):
        rows=synthetic(.3)
        for bad in (rows[:160],rows[:120]+rows[150:],rows+[dict(topic='collision',count=1,t=.2)]):
            with self.assertRaises(ValueError):
                measure(bad,7.2,.3)
        with self.assertRaises(ValueError):
            measure(rows,7.2,1)
        for e in rows:
            if e['topic']=='ego':e['vx']*=-1
        with self.assertRaises(ValueError):
            measure(rows,7.2,.3)
