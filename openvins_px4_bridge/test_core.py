import unittest, math
from core import convert, OPTICAL

class Frames(unittest.TestCase):
    def test_axis_time(self):
        # optical right,down,forward in FLU; body aligned with world FRD
        m=convert((10,10.04,[1,2,3],[-.5,.5,-.5,.5],[.01,.02,.03,.004,.005,.006]),OPTICAL,9)
        self.assertEqual(m['position'],[1,-2,-3])
        self.assertEqual(abs(m['q'][0]),1)
        self.assertEqual(m['timestamp']-m['timestamp_sample'],40000)
        self.assertTrue(all(map(math.isnan,m['velocity'])))
        self.assertEqual(m['orientation_variance'],[.006,.004,.005])

    def test_turn(self):
        for s in (-1,1):
            h=math.sqrt(.5)
            m=convert((10,10.02,[0]*3,[0,0,s*h,h],[.01]*6),(0,1,0,0),9)
            self.assertAlmostEqual(m['q'][3]/m['q'][0],-s)

    def test_invalid(self):
        for now,w in [(10,0),(10.2,1),(9,1)]:
            with self.assertRaises(ValueError):
                convert((10,now,[0]*3,[0,0,0,w],[.01]*6),OPTICAL,9)
