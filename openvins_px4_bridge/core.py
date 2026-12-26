"""Bench only. Hamilton wxyz internally. No translation of the IMU origin."""
import math

OPTICAL=(.5,-.5,-.5,-.5)  # body FRD -> nominal right/down/forward

def mul(a,b):
    w,x,y,z=a
    s,i,j,k=b
    return [w*s-x*i-y*j-z*k,w*i+x*s+y*k-z*j,w*j-x*k+y*s+z*i,w*k+x*j-y*i+z*s]

def unit(q):
    n=math.hypot(*q)
    if not .99<=n<=1.01:
        raise ValueError("rotation")
    return [x/n for x in q]

def convert(sample,mounting,clock):
    t,now,p,q,c=sample
    if not all(map(math.isfinite,[t,now,clock,*p,*q,*c])) or max(map(abs,p))>10000:
        raise ValueError("invalid")
    if not clock<t<=now<=t+.120:
        raise ValueError("time")
    if len(c)==36:
        c=c[::7]
    if len(c)!=6 or min(c)<0 or max(c)>.04 or not any(c):
        raise ValueError("covariance")
    x,y,z=p
    wxyz=unit([q[3],*q[:3]])
    if mounting not in (OPTICAL,(0,1,0,0)):
        raise ValueError("unsupported mounting")
    # Both supported transforms are signed permutations; off-diagonals
    # do not contribute to rotated diagonals. Angular errors assumed IMU-local.
    orientation=[c[5],c[3],c[4]] if mounting==OPTICAL else list(c[3:])
    return dict(timestamp=round((now-clock)*1e6),timestamp_sample=round((t-clock)*1e6),
        position=[x,-y,-z],pose_frame=2,q=unit(mul(mul((0,1,0,0),wxyz),mounting)),
        position_variance=list(c[:3]),orientation_variance=orientation,
        velocity_frame=0,velocity=[math.nan]*3,angular_velocity=[math.nan]*3,
        velocity_variance=[math.nan]*3)
