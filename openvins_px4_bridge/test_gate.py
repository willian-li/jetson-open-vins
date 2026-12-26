import unittest,math
from gate import Gate

def feed(g,i,texture=10,x=0,w=1,c=.003,right=True):
    t=10+i/30
    for k in ('lr' if right else 'l'):
        g.update((k,t,t+.01,texture))
    return g.update(('p',t,t+.035,x,0,0,0,0,0,w,*([c]*6)))

class Safety(unittest.TestCase):
    def setUp(self):
        self.g=Gate()
        for i in range(20):
            m=feed(self.g,i)
        self.assertGreater(m['quality'],0)

    def test_cover_lock(self):
        self.assertIsNone(feed(self.g,20,1))
        for i in range(21,60):
            self.assertIsNone(feed(self.g,i))
        self.assertEqual(self.g.resets,1)

    def test_loss(self):
        for i in range(20,28):
            m=feed(self.g,i,right=False)
        self.assertIsNone(m)

    def test_jump(self):
        self.assertIsNone(feed(self.g,20,x=.25))

    def test_rotation(self):
        self.assertIsNone(self.g.update(('p',10.667,10.70,0,0,0,1,0,0,0,*([.003]*6))))

    def test_timeout(self):
        self.g.tick(12)
        self.assertTrue(self.g.lock)

    def test_bad(self):
        for bad in [dict(x=math.nan),dict(c=.05),dict(w=0)]:
            self.setUp()
            self.assertIsNone(feed(self.g,20,**bad))

    def test_rollback(self):
        self.assertIsNone(feed(self.g,15))
        self.assertTrue(self.g.lock)
