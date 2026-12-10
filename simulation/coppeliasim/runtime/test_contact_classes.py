import unittest
from contact_classes import classify_contacts


def batch(t, steps, samples=()):
    return dict(time=t, collision_steps=steps, samples=list(samples))


class ContactClassesTest(unittest.TestCase):
    def test_struck_while_still_and_own_while_moving(self):
        samples = [dict(t=k * .1, v=0. if k < 50 else .4) for k in range(100)]
        batches = [batch(1., 0),
                   batch(2., 3, [dict(t=1.9, collision_steps=1, aliases=['ScriptedTrader0']),
                                 dict(t=2.0, collision_steps=3, aliases=['ScriptedTrader0'])]),
                   batch(7., 5, [dict(t=7.0, collision_steps=5, aliases=['ScriptedTrader1'])]),
                   batch(8., 6, [dict(t=8.0, collision_steps=6, aliases=['Block3'])])]
        r = classify_contacts(batches, samples)
        self.assertEqual(r['steps'], dict(struck=3, own_traffic=2, static=1, unknown=0))
        self.assertEqual([e['kind'] for e in r['episodes']], ['struck', 'own_traffic', 'static'])
        self.assertEqual(r['first']['aliases'], ['ScriptedTrader0'])

    def test_a_shove_stays_struck_although_we_move_during_it(self):
        samples = [dict(t=k * .1, v=0. if k < 30 else .5) for k in range(60)]      # still until 3.0 s, then pushed
        batches = [batch(4., 6, [dict(t=3.0 + .1 * i, collision_steps=i + 1, aliases=['ScriptedTrader0']) for i in range(6)])]
        r = classify_contacts(batches, samples)
        self.assertEqual(r['steps']['struck'], 6)
        self.assertEqual(len(r['episodes']), 1)

    def test_no_telemetry_is_unknown(self):
        r = classify_contacts([batch(1., 4)], [dict(t=1., v=0.)])
        self.assertEqual(r['steps']['unknown'], 4)

    def test_no_contact(self):
        r = classify_contacts([batch(1., 0)], [])
        self.assertIsNone(r['first'])


if __name__ == '__main__':
    unittest.main()
