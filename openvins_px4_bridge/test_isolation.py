import unittest
from isolation import check

class Sandbox(unittest.TestCase):
    def test_refuse(self):
        for arg in (dict(net=['lo','eth0']),dict(dev=['/dev/ttyUSB0']),dict(args=['--ros-args']),dict(topic='/fmu/in/vehicle_visual_odometry'),dict(ipc='host')):
            with self.assertRaises(RuntimeError):
                check(**arg)
    def test_preview(self):
        check(net=['lo'],dev=['/dev/video1'],topic='/bench/ov/preview')
