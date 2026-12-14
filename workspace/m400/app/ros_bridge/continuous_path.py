"""Recognize only four explicit, equal, orthogonal horizontal square legs."""
from math import hypot,isfinite
from .motion_client import goal_fields

def square_at(steps,index):
    group=steps[index:index+4]
    if len(group)!=4 or any(s.get('action')!='relative_move' for s in group):return None
    try:values=[goal_fields(s) for s in group]
    except (ValueError,TypeError,KeyError):return None
    vectors=[(v['forward_m'],v['left_m'],v['up_m']) for v in values]
    if any(not all(isfinite(n) for n in v) or v[2]!=0 for v in vectors):return None
    side=hypot(*vectors[0][:2]);turn=0
    if not .5<=side<=10:return None
    for n,(x,y,_) in enumerate(vectors):
        a,b,_=vectors[(n+1)%4]
        cross=x*b-y*a
        if abs(hypot(x,y)-side)>1e-6 or abs(x*a+y*b)>1e-6 or n and cross*turn<=0:return None
        turn=cross
    if hypot(sum(v[0] for v in vectors),sum(v[1] for v in vectors))>=1e-6:return None
    return group
