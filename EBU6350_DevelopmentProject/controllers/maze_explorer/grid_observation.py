"""Short-ray grid-face association from onboard range and known geometry only."""
import math
import numpy as np
HEADINGS=(math.pi/2,0.,-math.pi/2,math.pi)
def wrap(a):return math.atan2(math.sin(a),math.cos(a))
def grid_observation(x,y,theta,front,direction):
    angle=wrap(theta-HEADINGS[direction])
    if not all(math.isfinite(v) for v in (x,y,theta,front)) or not (.06<front<.6 and abs(angle)<.08):return None
    sign=(1,1,-1,-1)[direction];axis=direction%2;current=y if axis==0 else x
    distance=(front+.034)*math.cos(angle)+.0018*math.sin(angle)
    projected=current+sign*distance
    index=round((projected+sign*.01)/.25)
    if not ((-15<=index<=0) if axis==0 else (0<=index<=15)):return None
    plane=index*.25-sign*.01;residual=plane-projected
    if abs(residual)>=.08:return None
    return dict(direction=direction,axis=axis,plane=plane,residual=residual,key=(direction,index))
def confirmed_correction(plane,direction,poses,ranges):
    if len(ranges)<4 or len(poses)!=len(ranges):return None
    sign=(1,1,-1,-1)[direction];axis=direction%2;deltas=[]
    for pose,front in zip(poses,ranges):
        angle=wrap(pose[2]-HEADINGS[direction])
        if not (.06<front<.65 and abs(angle)<.12):return None
        current=pose[1] if axis==0 else pose[0]
        distance=(front+.034)*math.cos(angle)+.0018*math.sin(angle)
        inferred=round((current+sign*distance+sign*.01)/.25)*.25-sign*.01
        if abs(inferred-plane)>.001:return None
        deltas.append(plane-sign*distance-current)
    correction=float(np.median(deltas));spread=float(np.std(deltas))
    if abs(correction)>=.08 or spread>.004:return None
    return correction,spread
