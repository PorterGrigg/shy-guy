"""Write your method below. Run this file to watch the resulting motion."""

import time
import numpy as np
from exam_robot import arm

from byu_robomanip.visualization import VizScene
from byu_robomanip import kinematics as kin
from numpy.typing import NDArray


def ik_position_improved(
        arm,
        target: NDArray,
        q0: list[float] | NDArray | None = None,
        obst_location: NDArray = None,
        obst_radius: float = 1.0,
        force: bool = True,
        tol: float = 1e-4,
        K_attract: NDArray = None,
        K_repel: NDArray = None,
        kd: float = 0.001,
        kd_repel: float = 0.001,
        max_iter: int = 100,
        collisionBuffer: float = 0.3,
        debug: bool = False,
    ) -> tuple[NDArray, NDArray, int, bool]:
        # the following lines of code are data type and error checking. You don't need to understand
        # all of it, but it is helpful to keep.
        if isinstance(q0, np.ndarray):
            q = q0
        elif q0 == None:
            q = np.array([0.0] * arm.n)
        else:
            q = np.array(q0)

        # Try basic check for if the target is in the workspace.
        # Maximum length of the arm is sum(sqrt(d_i^2 + a_i^2)), distance to target is norm(A_t)
        target_distance = np.linalg.norm(target)
        target_in_reach = target_distance <= arm.reach
        if not force:
            assert target_in_reach, "Target outside of reachable workspace!"
        if not target_in_reach:
            print("Target out of workspace, but finding closest solution anyway")

        assert isinstance(
            K_attract, np.ndarray
        ), "Gain matrix 'K' must be provided as a numpy array"
        ###############################################################################################
        ###############################################################################################

        def get_error(q):
            cur_position = arm.fk(q)[:3, 3]
            e = target - cur_position
            return e

        def getPoints(p1, p2, divisions):
            points = np.linspace(p1, p2, divisions)
            return points[1:]

        def getPoint2Obst(point, obstacle):
            return np.linalg.norm(obstacle - point)

        def getPoint2Obst_vector(point, obstacle):
            return point - obstacle

        def checkCollision(point, obstacle, radius):
            dist = getPoint2Obst(point, obstacle)
            if dist <= radius:
                return True
            elif dist > radius:
                return False
            else:
                raise ValueError("invalid collision stuff")

        def checkFullCollision(pointList, obstacle, radius):
            collisionList = np.array([])
            for i in range(len(pointList)):
                currentCollision = checkCollision(pointList[i],obstacle, radius)
                collisionList = np.append(collisionList, currentCollision)
            return collisionList

        def interJacobian_3_4(point, q):
            dist = np.linalg.norm(point - np.array([0,0,4]))
            interDH = [[np.pi/2, 4, 0, -np.pi/2],
                [(5*np.pi)/6, 0, 0, np.pi/2],
                [0, dist, 0, np.pi/2]]
            interArm = kin.SerialArm(interDH)
            interArmJacob = interArm.jacob(q[:3])[:3, :]
            # viz = VizScene()
            # viz.add_arm(interArm)
            # viz.hold()
            return interArmJacob

        def interJacobian_4_end(point, q, fullarm):
            end = fullarm.fk(q, index=3)[:3, 3]
            dist = np.linalg.norm(point - end)
            interDH = [[np.pi/2, 4, 0, -np.pi/2],
                    [(5*np.pi)/6, 0, 0, np.pi/2],
                    [0, 4, 0, np.pi/2],
                    [(5*np.pi)/6, 0, dist, -np.pi/2]]
            interArm = kin.SerialArm(interDH)
            interArmJacob = interArm.jacob(q)[:3, :]
            # viz = VizScene()
            # viz.add_arm(interArm)
            # viz.hold()
            return interArmJacob

        def q_dot_repel(J_point, K_repel, dist, kd_repel=kd):
            q_dot = J_point.T @ np.linalg.inv(J_point @ J_point.T + (kd_repel**2) * np.eye(3)) @ (K_repel @ dist)
            return q_dot


        def smoothRepel(point, buffer):
            vect = getPoint2Obst_vector(point, obst_location)
            dist = np.linalg.norm(vect)
            a = dist - obst_radius
            if a >= buffer:
                return np.zeros(3)
            magnitude = (buffer - a) / buffer
            return (magnitude * vect) / dist

        def getAllRepel(q_curr):
            joint_3_pos = arm.fk(q_curr, index=2)[:3, 3]
            joint_4_pos = arm.fk(q_curr, index=3)[:3, 3]
            joint_end_pos = arm.fk(q_curr, index=4)[:3, 3]
    
            divisions_3_4 = 20
            divisions_4_end = 10
    
            points_3_4 = getPoints(joint_3_pos, joint_4_pos, divisions_3_4)
            points_4_end = getPoints(joint_4_pos, joint_end_pos, divisions_4_end)
    
            # collisionBuffer = 0.3
            size = arm.n
            q_total = np.zeros(size)

            for i in points_3_4:
                if checkCollision(i, obst_location, obst_radius + collisionBuffer):
                    interJac = interJacobian_3_4(i, q_curr)
                    qd = q_dot_repel(interJac, K_repel, smoothRepel(i, collisionBuffer), kd_repel)
                    q_total[:3] += qd

            for i in points_4_end:
                if checkCollision(i, obst_location, obst_radius + collisionBuffer):
                    interJac = interJacobian_4_end(i, q_curr, arm)
                    qd = q_dot_repel(interJac, K_repel, smoothRepel(i, collisionBuffer), kd_repel)
                    q_total += qd
    

            return q_total

        def simp(number, tol=1e-10):
            number[np.abs(number) < tol] = 0
            return number

        
        error = get_error(q)
        
        iters = 0

        if debug:
            from byu_robomanip.visualization import VizScene

            viz = VizScene()
            viz.add_arm(arm)
            viz.add_marker(target)
            viz.add_obstacle(obst_location, rad=obst_radius)
            viz.update(qs=[q])


        q_s = [q.copy()]

        if type(obst_location) != type(None):
            obst_x_y = simp(obst_location[:2])
            target_x_y = simp(target[:2])
            arm_x_y = simp(arm.fk(q)[:2, 3])

            tolerance = 0.1

            for i in range(2):
                if ((np.abs(obst_x_y[i] - target_x_y[i])) <= tolerance) and ((np.abs(arm_x_y[i] - target_x_y[i])) <= tolerance):
                    q = q + [0.1, 0, 0, 0]
                    q_s.append(q.copy())
        

        while np.linalg.norm(error) > tol and iters < max_iter:

            # find Jacobain for current q
            J = arm.jacob(q)[:3, :]

            if K_attract is None:
                K_attract = np.array([[1, 0, 0], [0, 1, 0], [0, 0, 1]]) # TUNE
            
            q_dot_des = J.T @ np.linalg.inv(J @ J.T + (kd**2) * np.eye(3)) @ (K_attract @ error)

            if type(obst_location) != type(None):
                q_dot_repel_full_list = getAllRepel(q)

            # Store old q
            q_previous = q
            
            # update q
            if type(obst_location) != type(None):
                q = q + q_dot_des + q_dot_repel_full_list
            else:
                q = q + q_dot_des

            # cap change in q
            threshold = np.pi/200
            for i in range(len(q)):
                if np.abs(q_previous[i] - q[i]) >= threshold:
                    q[i] = q_previous[i] + (np.sign(q[i] - q_previous[i]) * threshold)

            # add q to list
            q_s.append(q.copy())

            # calc error
            error = get_error(q)

            # draw arm if debug is true
            if debug:
                viz.update(qs=[q])

            iters += 1

        if debug:
            viz.hold()

        q_f = q

        error_f = error

        converged = np.linalg.norm(error) <= tol

        return q_s, q_f, error_f, iters, converged



def compute_robot_path(q_init, goal, obst_location, obst_radius):
    # Use arm and your own homework library to compute the path.
    # Return a list of joint configurations (or a NumPy array with one per row).
    # Include q_init first. Use radians for revolute joints and meters for prismatic joints.
    q_s = []

    # TODO: implement your method here.
    # Save the initial row with q_s.append(q_init.copy()); use q = q_init.copy() to work.
    # Store each configuration using q_s.append(q.copy()).

    K_att = np.array([[0.03, 0, 0], [0, 0.03, 0], [0, 0, 0.03]])
    K_rep = np.array([[0.2, 0, 0], [0, 0.2, 0], [0, 0, 0.2]])
    kd_att = 0.1
    kd_rep = 0.05
    iterations = 5001
    buffer = 0.2

    results = ik_position_improved(arm, goal, q_init, obst_location, obst_radius, K_attract=K_att, K_repel=K_rep, kd=kd_att, kd_repel=kd_rep, max_iter=iterations, collisionBuffer=buffer)

    q_s = results[0]

    return q_s


if __name__ == "__main__":
    # These values are for your own testing. The instructor will also use other cases.
    from byu_robomanip.visualization import VizScene

    q_0 = np.zeros(arm.n)
    goal = np.array([0.0, 2.0, 4.0])
    obst_position = np.array([0.0, 2.5, 2.0])
    obst_rad = 1.0

    q_s = compute_robot_path(q_0, goal, obst_position, obst_rad)
    if len(q_s) == 0:
        raise ValueError(
            "No path returned. Implement compute_robot_path before running it."
        )

    viz = VizScene()
    viz.add_arm(arm)
    viz.add_marker(goal, radius=0.1)
    viz.add_obstacle(obst_position, rad=obst_rad)
    viz.update(qs=[q_0.tolist()])
    for q in q_s:
        viz.update(qs=[np.asarray(q).tolist()])
        time.sleep(0.02)
    viz.hold()
