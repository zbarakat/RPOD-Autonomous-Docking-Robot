"""Offline frame conversion for raw PnP poses. All translations in metres.
T_A_B maps coordinates in B into A. No physical extrinsics are assumed.
Pass native PnP rotation/translation, not v4.4's roll-corrected translation.
"""
import numpy as np

def transform(R, t):
    R=np.asarray(R,dtype=float); t=np.asarray(t,dtype=float).reshape(3)
    if R.shape!=(3,3) or not np.isfinite(R).all() or not np.isfinite(t).all() or not np.allclose(R.T@R,np.eye(3),atol=1e-7) or not np.isclose(np.linalg.det(R),1,atol=1e-7):
        raise ValueError('Expected proper rotation and finite translation')
    T=np.eye(4); T[:3,:3]=R; T[:3,3]=t; return T

def check(T):
    T=np.asarray(T,dtype=float)
    if T.shape!=(4,4) or not np.allclose(T[3],[0,0,0,1],atol=1e-8): raise ValueError('Invalid homogeneous transform')
    return transform(T[:3,:3],T[:3,3])

def inverse(T):
    T=check(T); R=T[:3,:3].T; return transform(R,-R@T[:3,3])

def rz(a):
    c,s=np.cos(a),np.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])

def rodrigues(rv):
    r=np.asarray(rv,dtype=float).reshape(3)
    if not np.isfinite(r).all(): raise ValueError('Invalid rotation vector')
    a=np.linalg.norm(r)
    if a<1e-14: return np.eye(3)
    x,y,z=r/a; K=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+np.sin(a)*K+(1-np.cos(a))*(K@K)

def robot_pose(tag_id, R_C_tag, t_C_tag, T_B_C, tag_map):
    """Raw optical-frame PnP -> target-frame body pose and full transform.
    Physical tag_map and T_B_C must be measured; no default map.
    This is geometry only, not tag quality/ambiguity validation.
    """
    if tag_id not in tag_map: raise ValueError('Tag ID not in surveyed map')
    C=transform(R_C_tag,t_C_tag)
    if C[2,3]<=0: raise ValueError('Tag behind optical camera')
    T=check(tag_map[tag_id])@inverse(C)@inverse(T_B_C)
    forward=T[:3,0]
    if np.hypot(*forward[:2])<1e-6: raise ValueError('Planar heading undefined')
    return np.array([T[0,3],T[1,3],np.arctan2(forward[1],forward[0])]), T
