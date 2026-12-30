import unittest
from scheduler import Model, START, HOME, solve


class Checks(unittest.TestCase):
    def setUp(self):
        self.m = Model()
        self.route = tuple(self.m.tasks)

    def test_demo(self):
        m = self.m
        self.assertEqual(m.d['A1','B1'],42)
        for mode in (False,True):
            route,h = solve(m,mode)
            self.assertCountEqual(route,self.route)
            key,info,steps = m.evaluate(route,True)
            self.assertFalse(key[0])
            self.assertEqual(steps[-1]['id'],HOME)
            self.assertGreaterEqual(min(r['margin_pct'] for r in steps),0)
            self.assertEqual(info['cost'],h[-1])

    def test_limits(self):
        m = self.m
        for k,v in [('battery_pct',21),('max_distance_m',10),('max_time_s',20),('hard_deadlines',True)]:
            old = m.c[k]
            m.c[k] = v
            self.assertTrue(m.evaluate(self.route)[0])
            m.c[k] = old
        m.d[START,self.route[0]] = float('inf')
        self.assertTrue(m.evaluate(self.route)[0])

    def test_return_buffer(self):
        m = self.m
        m.c['return_factor'] = 10
        key,info,rows = m.evaluate(self.route,True)
        self.assertGreater(info['remaining_pct'],m.c['reserve_pct'])
        self.assertTrue(key[0])
        m.d[self.route[0],HOME] = float('inf')
        self.assertTrue(m.evaluate(self.route)[0])

    def test_priority_and_wait(self):
        m = self.m
        before = m.evaluate(self.route)[2]
        for i,(t,p,a,b) in m.tasks.items():
            m.tasks[i] = t,p*2,a,b
        self.assertGreater(m.evaluate(self.route)[2],before)
        m.tasks[self.route[0]] = 10,1,100,200
        self.assertAlmostEqual(m.evaluate(self.route,True)[2][0]['finish_s'],110)
