"""Causal depth-ray coverage witnesses, never a continuous free-space proof."""
from dataclasses import dataclass
from enum import Enum
from collections import Counter
from itertools import product
from math import hypot
import numpy as np


class RayStatus(str, Enum):
    SUPPORTED = 'supported_ray'
    BEHIND = 'behind_camera'
    NEAR = 'near_blind_zone'
    RANGE = 'outside_valid_range'
    IMAGE = 'outside_image'
    DEPTH = 'invalid_depth'
    OCCLUDED = 'depth_not_beyond_witness'
    NO_HISTORY = 'no_causal_history'


@dataclass(frozen=True)
class DepthScope:
    source_instance: int
    world_epoch: int
    world_frame: str
    camera_frame: str
    calibration_id: str


@dataclass
class DepthEvent:
    scope: DepthScope
    source_ns: int
    pose_source_ns: int
    available_ns: int
    camera_position: np.ndarray
    world_from_camera: np.ndarray
    intrinsics: tuple  # fx, fy, cx, cy
    depth_mm: np.ndarray


@dataclass
class WitnessResult:
    supported: bool
    supporting_source_ns: int | None
    reasons: dict
    geometric_blind: bool = False


def _rotation(matrix):
    matrix=np.asarray(matrix,dtype=float)
    if (matrix.shape!=(3,3) or not np.isfinite(matrix).all() or
            not np.allclose(matrix.T@matrix,np.eye(3),rtol=0,atol=1e-6) or
            abs(np.linalg.det(matrix)-1)>1e-6):
        raise ValueError('A proper, finite world-from-camera/body rotation is required')
    return matrix


def quaternion_matrix(xyzw):
    q=np.asarray(xyzw,dtype=float)
    if q.shape!=(4,) or not np.isfinite(q).all() or abs(np.linalg.norm(q)-1)>1e-6:
        raise ValueError('A unit Hamilton quaternion is required; no normalization fallback')
    x,y,z,w=q
    return _rotation(np.array([
        [1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]))


def _scope(scope):
    if (scope.source_instance<=0 or scope.world_epoch<=0 or not scope.world_frame or
            not scope.camera_frame or not scope.calibration_id or scope.world_frame==scope.camera_frame):
        raise ValueError('Explicit depth source, world and calibration scope required')


def _event(event):
    _scope(event.scope)
    if (event.source_ns<=0 or event.pose_source_ns!=event.source_ns or
            event.available_ns<event.source_ns):
        raise ValueError('Exact image pose time and causal availability required')
    _rotation(event.world_from_camera)
    if np.shape(event.camera_position)!=(3,) or not np.isfinite(event.camera_position).all():
        raise ValueError('Invalid camera position')
    if (np.shape(event.intrinsics)!=(4,) or not np.isfinite(event.intrinsics).all() or
            min(event.intrinsics[:2])<=0):
        raise ValueError('Invalid camera calibration')
    if (not isinstance(event.depth_mm,np.ndarray) or event.depth_mm.ndim!=2 or event.depth_mm.dtype!=np.dtype('uint16') or
            not 32<=event.depth_mm.shape[0]<=1080 or not 32<=event.depth_mm.shape[1]<=1920):
        raise ValueError('A bounded uint16 depth image is required')


def _limits(error,depth_error,near,far):
    if (not np.isfinite([error,depth_error,near,far]).all() or not 0<error<=.5 or
            not 0<depth_error<=.5 or not 0<near<far<=20):
        raise ValueError('Explicit positive error and valid depth-range bounds required')


def _ray(point_camera,event,error,depth_error,near,far):
    low=point_camera-error;high=point_camera+error
    if high[2]<=0:
        return RayStatus.BEHIND
    if low[2]<near:
        return RayStatus.NEAR
    if high[2]>far:
        return RayStatus.RANGE
    fx,fy,cx,cy=event.intrinsics
    # Perspective extrema of the uncertainty box, including negative X/Y.
    u=[fx*x/z+cx for x in (low[0],high[0]) for z in (low[2],high[2])]
    v=[fy*y/z+cy for y in (low[1],high[1]) for z in (low[2],high[2])]
    height,width=event.depth_mm.shape
    if min(u)<0 or max(u)>width-1 or min(v)<0 or max(v)>height-1:
        return RayStatus.IMAGE
    x0,x1=int(np.floor(min(u))),int(np.ceil(max(u)))
    y0,y1=int(np.floor(min(v))),int(np.ceil(max(v)))
    patch=event.depth_mm[y0:y1+1,x0:x1+1]
    if np.any(patch<near*1000) or np.any(patch>far*1000):
        return RayStatus.DEPTH
    if float(patch.min())*.001-depth_error<=high[2]:
        # A nearer return can occlude the witness; it is not proof that the
        # queried body volume itself contains an obstacle.
        return RayStatus.OCCLUDED
    return RayStatus.SUPPORTED


def classify_ray(point_world, event, *, position_error_m=.05,
                 depth_error_m=.02, near_m=.5, far_m=3.):
    _limits(position_error_m,depth_error_m,near_m,far_m)
    _event(event)
    point=np.asarray(point_world,dtype=float)
    if point.shape!=(3,) or not np.isfinite(point).all():
        raise ValueError('Invalid witness point')
    camera=np.asarray(event.world_from_camera).T@(point-event.camera_position)
    return _ray(camera,event,position_error_m,depth_error_m,near_m,far_m)


def possible_frustum_overlap(point_world,event,position_error_m=.05):
    """False is a separating-plane witness, independent of depth-range limits."""
    _event(event)
    if not np.isfinite(position_error_m) or not 0<position_error_m<=.5:
        raise ValueError('Invalid geometric witness error bound')
    point=np.asarray(point_world,dtype=float)
    if point.shape!=(3,) or not np.isfinite(point).all():
        raise ValueError('Invalid geometric witness point')
    camera=np.asarray(event.world_from_camera).T@(point-event.camera_position)
    return _frustum_possible(camera,event,position_error_m)


def _frustum_possible(p,event,error):
    # Each inward image-frustum plane is n.p >= 0. If n.p + error*|n|
    # is negative, even the entire uncertainty ball lies outside that plane.
    # Passing these separate plane tests is necessary, not a proof of a joint
    # intersection or of any free-space/depth support.
    x,y,z=p
    if z+error<=0:
        return False
    fx,fy,cx,cy=event.intrinsics
    height,width=event.depth_mm.shape
    right=width-1-cx;bottom=height-1-cy
    return bool(fx*x+cx*z+error*hypot(fx,cx)>=0 and
                -fx*x+right*z+error*hypot(fx,right)>=0 and
                fy*y+cy*z+error*hypot(fy,cy)>=0 and
                -fy*y+bottom*z+error*hypot(fy,bottom)>=0)


def audit_witnesses(points_world, events, scope, *, source_ns, decision_ns,
                    history_ns=500000000, position_error_m=.05,
                    depth_error_m=.02, near_m=.5, far_m=3.):
    _scope(scope)
    _limits(position_error_m,depth_error_m,near_m,far_m)
    points=np.asarray(points_world,dtype=float)
    if (points.ndim!=2 or points.shape[1]!=3 or not 1<=len(points)<=4096 or
            not np.isfinite(points).all() or len(events)>512 or source_ns<=0 or
            decision_ns<source_ns or not 0<history_ns<=10000000000):
        raise ValueError('Invalid bounded witness query or history interval')
    eligible=[]
    seen=set()
    for event in events:
        if event.scope!=scope:
            continue
        if not source_ns-history_ns<=event.source_ns<=source_ns or event.available_ns>decision_ns:
            continue
        _event(event)
        if event.source_ns in seen:
            raise ValueError('Duplicate source event in depth history')
        seen.add(event.source_ns)
        eligible.append(event)
    eligible.sort(key=lambda event:event.source_ns,reverse=True)
    camera_points=[(points-event.camera_position)@np.asarray(event.world_from_camera) for event in eligible]
    results=[]
    for i in range(len(points)):
        reasons=Counter();support=None;possible_view=False
        for event,camera in zip(eligible,camera_points):
            possible_view |= _frustum_possible(camera[i],event,position_error_m)
            reason=_ray(camera[i],event,position_error_m,depth_error_m,near_m,far_m)
            if reason==RayStatus.SUPPORTED:
                support=event.source_ns
                break
            reasons[reason.value]+=1
        if not eligible:
            reasons[RayStatus.NO_HISTORY.value]=1
        results.append(WitnessResult(support is not None,support,dict(reasons),bool(eligible) and not possible_view))
    return results


def swept_box_witnesses(center_world, world_from_body, displacement_world,
                        half_extents):
    rotation=_rotation(world_from_body)
    center=np.asarray(center_world,dtype=float)
    displacement=np.asarray(displacement_world,dtype=float)
    half=np.asarray(half_extents,dtype=float)
    if (center.shape!=(3,) or displacement.shape!=(3,) or half.shape!=(3,) or
            not np.isfinite([center,displacement,half]).all() or
            np.any(half<=0) or np.any(half>1) or np.linalg.norm(displacement)>.3):
        raise ValueError('Invalid bounded swept-box witness profile')
    # This is deliberately a finite witness set, NOT a volume discretization
    # or continuous swept-volume certificate. Finding a gap is useful; absence
    # of a sampled gap cannot grant clearance.
    offsets=np.array(list(product((-1.,0.,1.),repeat=3)))*half
    return np.concatenate([center+fraction*displacement+offsets@rotation.T
                           for fraction in (0.,.5,1.)])
