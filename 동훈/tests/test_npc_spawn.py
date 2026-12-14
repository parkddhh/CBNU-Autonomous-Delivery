"""NPC lifecycle regression without a simulator connection."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import npc_spawn_client as api


def vehicle(number='1',x=10.,key=''):
    state=api.M['State']()
    state.actor_info.id.value=number
    state.actor_info.object_type=1
    state.actor_info.client_key=key
    state.transform.location.x=x
    return state


class SpawnTests(unittest.TestCase):
    def setUp(self):
        self.client=api.Client()
        self.states=[]
        self.commands=[]
        self.after=[vehicle()]
        self.error=True
        for name,fn in [('vehicles',lambda:self.states),('call',self.call),('time.sleep',lambda _:None)]:
            context=patch('npc_spawn_client.'+name,fn)
            context.start()
            self.addCleanup(context.stop)

    def call(self,method,request):
        self.commands.append(method)
        if method=='SpawnVehicle':
            self.states.extend(self.after)
            if self.error:
                raise RuntimeError('Unknown error')
            return '1'
        if method=='DestroyActor':
            self.states=[s for s in self.states if s.actor_info!=request]

    def spawn(self):
        return self.client.spawn((10.,0.,0.),0.,10.,'K5',8.,(24.,0.,0.))

    def test_partial_success(self):
        self.assertEqual(self.spawn(),'1')
        self.assertTrue(self.client.recovered)
        self.assertEqual(self.commands,['SpawnVehicle','SetVehicleDestination',
                                        'SetVehicleDynamicsSpeedLimit','SetPause','SetVelocity'])

    def test_reused_number_new_key(self):
        self.error=False
        manual=vehicle('3',40.)
        self.states=[manual]
        self.spawn()
        key=self.client.key
        self.client.cleanup()
        self.assertEqual(self.states,[manual])
        self.assertEqual(self.spawn(),'1')
        self.assertNotEqual(self.client.key,key)

    def test_ambiguous_or_unmatched(self):
        for after in ([],[vehicle('2'),vehicle('3')],[vehicle(key='other')],[vehicle(x=14.)]):
            self.states=[]
            self.commands=[]
            self.after=after
            with self.assertRaises(RuntimeError):
                self.spawn()
            self.client.cleanup()
            self.assertEqual(self.commands,['SpawnVehicle'])

    def test_existing_car(self):
        self.states=[vehicle()]
        with self.assertRaises(RuntimeError):
            self.spawn()
        self.client.cleanup()
        self.assertFalse(self.commands)


if __name__=='__main__':
    unittest.main()
