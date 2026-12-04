
from mapUtilities import *
from a_star import *
import time
POINT_PLANNER=0; TRAJECTORY_PLANNER=1

class planner:
    def __init__(self, type_, mapName="arena"):

        self.type=type_
        self.mapName=mapName

    
    def plan(self, startPose, endPose):
        
        if self.type==POINT_PLANNER:
            return self.point_planner(endPose)
        
        elif self.type==TRAJECTORY_PLANNER:
            self.costMap=None
            self.initTrajectoryPlanner()
            return self.trajectory_planner(startPose, endPose)


    def point_planner(self, endPose):
        # a single point is a tuple: decisions.py treats a list as a path
        return tuple(endPose)

    def initTrajectoryPlanner(self):
        
        self.m_utilites=mapManipulator(self.mapName, laser_sig=0.64)
        self.costMap=self.m_utilites.make_likelihood_field()
        
        
    def trajectory_planner(self, startPoseCart, endPoseCart):
        
        scale_factor = 4 # if you change this to 4, it would extremely fast

        startPose=self.m_utilites.position_2_cell(startPoseCart)
        endPose=self.m_utilites.position_2_cell(endPoseCart)

        start_time = time.time()
        
        startPose = [int(i/scale_factor) for i in startPose]
        endPose   = [int(j/scale_factor) for j in endPose]

        mazeOrigin = self.m_utilites.position_2_cell([0,0])
        path = search(self.costMap, startPose, endPose, scale_factor)

        # no path, e.g. the goal is inside an obstacle (or its inflation)
        if path is None:
            print("no path found to this goal, choose another one")
            return None

        end_time = time.time()


        print(f"the time took for a_star calculation was {end_time - start_time}")

        path_ = [[x*scale_factor, y*scale_factor] for x,y in path ]
        Path = np.array(list(map(self.m_utilites.cell_2_position, path_ )))

        allObstacles = np.array(self.m_utilites.getAllObstacles())

        plt.plot(allObstacles[:,0], allObstacles[:,1], '.')
        plt.plot(Path[:,0], Path[:,1], '*')
        plt.plot(0,0,'*')
        plt.plot(self.m_utilites.getOrigin()[0],
                 self.m_utilites.getOrigin()[1], '*')
        
        return Path.tolist()

        plt.plot(allObstacles[:,0], allObstacles[:,1], '.')
        plt.plot(Path[:,0], Path[:,1], '*')
        plt.plot(0,0,'*')
        plt.plot(self.m_utilites.getOrigin()[0],
                 self.m_utilites.getOrigin()[1], '*')

        plt.show()
        
        return Path.tolist()


if __name__=="__main__":

    m_utilites=mapManipulator()
    map_likelihood=m_utilites.make_likelihood_field()
    path=search(map_likelihood, 0, [70,90], [100,90])
    print( list(map(m_utilites.cell_2_position, path)))
