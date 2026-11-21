"""Cartesian SIM transitions, using IK without hardware commands."""
import math
from .geometry3d import multiply,axis_rotation
from .arm_simulation import rotation_error


def matrix_pose(matrix):
    pitch=math.asin(max(-1.,min(1.,-matrix[2][0])))
    if abs(math.cos(pitch))>1e-7:
        roll=math.atan2(matrix[2][1],matrix[2][2]);yaw=math.atan2(matrix[1][0],matrix[0][0])
    else:roll=0.;yaw=math.atan2(-matrix[0][1],matrix[1][1])
    return [matrix[i][3]*1000 for i in range(3)]+[math.degrees(v) for v in (roll,pitch,yaw)]


def straight_poses(start,end,step=.01,angle_step=math.radians(3)):
    rotation=rotation_error(end,start);angle=math.sqrt(sum(v*v for v in rotation))
    axis=tuple(v/angle for v in rotation) if angle>1e-10 else (0.,0.,1.)
    distance=math.dist([start[i][3] for i in range(3)],[end[i][3] for i in range(3)])
    count=max(1,math.ceil(max(distance/step,angle/angle_step)))
    for i in range(1,count+1):
        t=i/count;matrix=[list(row) for row in multiply(axis_rotation(axis,angle*t),start)]
        for j in range(3):matrix[j][3]=start[j][3]+(end[j][3]-start[j][3])*t
        yield matrix


def straight_joint_path(kin,start_q,end_q,edge_clear):
    path=[list(start_q)];start=kin.fk(start_q);end=kin.fk(end_q)
    try:
        for target in straight_poses(start,end):
            q=kin.ik(matrix_pose(target),path[-1],iterations=180,position_tolerance=.0005,rotation_tolerance=.004)
            if max(abs(a-b) for a,b in zip(q,path[-1]))>.25:return None
            if not edge_clear(path[-1],q):return None
            path.append(q)
        # The next contact segment was planned for this exact IK branch.
        if max(abs(a-b) for a,b in zip(path[-1],end_q))>.025:return None
        if not edge_clear(path[-1],end_q):return None
        path.append(list(end_q))
        return path
    except ValueError:return None
