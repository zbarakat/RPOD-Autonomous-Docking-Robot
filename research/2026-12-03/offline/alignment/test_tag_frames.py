import unittest
import numpy as np
from tag_frames import transform, inverse, rz, rodrigues, robot_pose
class Frames(unittest.TestCase):
    def setUp(self):
        # Synthetic fixtures, not measured hardware. Body +x forward, +y left.
        self.C=transform(np.array([[0,0,1],[-1,0,0],[0,-1,0]])@np.diag([-1,-1,1]),[.055,0,.06])
        front=np.array([[0,0,-1],[-1,0,0],[0,1,0]])
        self.tags={0:transform(front,[.085,0,.06]),1:transform(rz(-np.pi/4)@front,[0,.115,.06]),2:transform(rz(np.pi/4)@front,[0,-.115,.06])}
    def test_three_tags(self):
        for x,y,a in [(-.6,0,0),(-.5,.15,-.2),(-.5,-.15,.2)]:
            B=transform(rz(a),[x,y,0]); native=inverse(B@self.C)
            for i,tag in self.tags.items():
                obs=native@tag; pose,T=robot_pose(i,obs[:3,:3],obs[:3,3],self.C,self.tags)
                np.testing.assert_allclose(pose,[x,y,a],atol=1e-12); np.testing.assert_allclose(T,B,atol=1e-12)
    def test_known_front(self):
        # Aligned camera 0.43 m from tag, rolled 180 degrees.
        R=np.diag([-1,1,-1]); pose,_=robot_pose(0,R,[0,0,.43],self.C,self.tags)
        np.testing.assert_allclose(pose,[-.4,0,0],atol=1e-12)
    def test_unknown_and_bad_pose(self):
        for i,R,t in [(99,np.eye(3),[0,0,1]),(0,np.eye(3),[0,0,-1]),(0,np.diag([1,1,-1]),[0,0,1])]:
            with self.assertRaises(ValueError): robot_pose(i,R,t,self.C,self.tags)
    def test_rodrigues(self):
        np.testing.assert_allclose(rodrigues([0,0,np.pi/2]),rz(np.pi/2),atol=1e-12)
if __name__=='__main__': unittest.main(verbosity=2)
