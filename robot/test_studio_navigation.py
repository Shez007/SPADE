import unittest
from types import SimpleNamespace as N
from studio_navigation import frontier_goals

class StudioNavigation(unittest.TestCase):
    def test_reachable_frontiers_and_frame_isolation(self):
        w,h=30,16
        cells=[0 if x<24 else -1 for y in range(h) for x in range(w)]
        grid=N(header=N(frame_id="map"),info=N(width=w,height=h,resolution=.1,origin=N(position=N(x=0,y=0),orientation=N(x=0,y=0,z=0,w=1))),data=cells)
        pose={"x":.4,"y":.7,"frame":"map"}
        goals=frontier_goals(grid,pose)
        self.assertTrue(goals);self.assertAlmostEqual(goals[0]["x"],2.35)
        self.assertFalse(frontier_goals(grid,{**pose,"frame":"odom"}))
        for y in range(h): cells[y*w+12]=100
        self.assertFalse(frontier_goals(grid,pose))
