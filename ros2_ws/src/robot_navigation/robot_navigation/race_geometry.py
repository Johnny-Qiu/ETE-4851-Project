"""Parameterized race surface and labelled ground-truth camera observations."""
import math
from robot_description.geometry import steering_joint_limit


def tire_reach_lower_bound(geometry, pivot_y, forward_dot, left_dot, up_dot):
    """Guaranteed leading tire reach along course, allowing any permitted steer.

    Uses the actual CAD spindle offset, not a guessed fixed clearance. Both
    axle tires reach at least this far; disk width can only add support.
    Dot products project the body's axes onto the 3D course tangent.
    """
    lock = steering_joint_limit(geometry, pivot_y)
    spindle = abs(geometry['track_width_m']/2-abs(pivot_y))
    f, y, z = abs(forward_dot), abs(left_dot), abs(up_dot)
    return (geometry['wheelbase_m']/2*f-geometry['track_width_m']/2*y
            -spindle*(math.sin(lock)*f+(1-math.cos(lock))*y)
            +geometry['wheel_radius_m']*(f*math.cos(lock)-y*math.sin(lock)-z))


def course_spec(length_m,grade_deg,*,lanes=3,margin_m=3.,tape_width_m=.05):
    if not all(type(v) in (int,float) and math.isfinite(v) for v in (length_m,grade_deg,margin_m,tape_width_m)) or length_m<=0 or margin_m<=0 or not 0<=grade_deg<45:raise ValueError('Explicit positive length and 0..45 degree uphill grade required')
    if type(lanes) is not int or lanes<1 or lanes%2!=1:raise ValueError('Use an odd positive number of lanes, assigned lane at centre')
    if not 0<tape_width_m<.2:raise ValueError('Invalid scenario tape width')
    angle=math.radians(grade_deg)
    return dict(length_m=length_m,grade_deg=grade_deg,lane_width_m=1.524,lanes=lanes,margin_m=margin_m,
                tape_width_m=tape_width_m,origin=[0.,0.,margin_m*math.sin(angle)+.1],
                tangent=[math.cos(angle),0.,math.sin(angle)],normal=[-math.sin(angle),0.,math.cos(angle)],
                minimum_s=-margin_m,maximum_s=length_m+margin_m,max_perception_range_m=4.,
                source='Lane width: STRATEGY 0B; grade/length/lanes/margins/tape width are explicit simulation scenario values, not field measurements')


def course_point(course,s,y,height=0.):
    return [course['origin'][i]+s*course['tangent'][i]+height*course['normal'][i]+(y if i==1 else 0.) for i in range(3)]


def course_position(course,p):
    return sum((p[i]-course['origin'][i])*course['tangent'][i] for i in range(3))


def local_point(matrix,p):
    delta=[p[i]-matrix[4*i+3] for i in range(3)]
    return [sum(matrix[4*i+j]*delta[i] for i in range(3)) for j in range(3)]


def visible(matrix,p,camera):
    x,y,z=local_point(matrix,p)
    if z<=.02:return False
    half=math.tan(camera['horizontal_fov_rad']/2)
    vertical = math.tan(camera['vertical_fov_rad']/2) if 'vertical_fov_rad' in camera else half*camera['resolution'][1]/camera['resolution'][0]
    return abs(x/z)<=half and abs(y/z)<=vertical


def lane_from_truth(course,cameras,truth,stamp):
    """Same sign/distance contract as robot_perception.lane, with real FOV gates.

    Matrices use CoppeliaSim's row-major 3x4 convention (camera Z looks out).
    This is geometric ground truth, never a claim of image-based detection.
    """
    body=truth['base_matrix'];forward=[body[0],body[4],body[8]]
    heading=math.atan2(forward[1],sum(forward[i]*course['tangent'][i] for i in range(3)))
    result=[];half_width=course['lane_width_m']/2
    for name,sign in (('front',1),('rear',-1)):
        matrix=truth['camera_matrices'][name];camera=cameras[name]
        position=[matrix[3],matrix[7],matrix[11]];s=course_position(course,position)
        seen=0
        for side in (-1,1):
            distances=[]
            for i in range(1,9):
                distance=i*.5;location=s+sign*distance
                if course['minimum_s']<=location<=course['maximum_s'] and visible(matrix,course_point(course,location,side*half_width,.0015),camera):distances.append(distance)
            if distances and max(distances)-min(distances)>=.6:seen+=1
        confidence=1. if seen==2 else .55 if seen==1 else 0.
        # Match the real detector's finite heading search, rather than seeing behind.
        if abs(heading)>.45:confidence=0.
        # Contract distance is to the first (near) edge of the tape in travel
        # direction. Controller adds tape width before checking the far edge.
        target=(course['length_m'] if name=='front' else 0.)-sign*course['tape_width_m']/2
        distance=sign*(target-s);tape=None
        if confidence and 0<=distance<=course['max_perception_range_m']:
            count=sum(visible(matrix,course_point(course,target,(-half_width+.08)+(course['lane_width_m']-.16)*i/8,.0015),camera) for i in range(9))
            if count>=5:tape=distance
        result.append(dict(stamp=stamp,camera=name,lateral_offset_m=sign*(position[1]-course['origin'][1]),
                           heading_err_rad=heading,lane_width_m=course['lane_width_m'],confidence=confidence,
                           tape_distance_m=tape,source='ground_truth'))
    return result
