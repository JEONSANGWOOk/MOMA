"""Cached display-only outlines of large connected map-cloud components."""
import math
from collections import defaultdict


def large_obstacle_outline(model,cell=.06):
    cloud=getattr(model,'cloud',())
    key=(id(cloud),len(cloud),cell)
    if getattr(model,'_display_outline_key',None)==key:return model._display_outline
    occupied=set()
    for p in cloud:
        if len(p)>=2 and math.isfinite(p[0]) and math.isfinite(p[1]):
            occupied.add((math.floor(p[0]/cell),math.floor(p[1]/cell)))
    remaining=set(occupied);large=set()
    while remaining:
        first=remaining.pop();group=[first];todo=[first]
        while todo:
            x,y=todo.pop()
            for dx,dy in ((-1,-1),(-1,0),(-1,1),(0,-1),(0,1),(1,-1),(1,0),(1,1)):
                q=(x+dx,y+dy)
                if q in remaining:remaining.remove(q);group.append(q);todo.append(q)
        if len(group)>=8 and max(max(x for x,y in group)-min(x for x,y in group),max(y for x,y in group)-min(y for x,y in group))*cell>=.35:
            large.update(group)
    # Merge collinear exterior edges; never bridge free space between components.
    horizontal=defaultdict(list);vertical=defaultdict(list)
    for x,y in large:
        if (x,y-1) not in large:horizontal[y].append(x)
        if (x,y+1) not in large:horizontal[y+1].append(x)
        if (x-1,y) not in large:vertical[x].append(y)
        if (x+1,y) not in large:vertical[x+1].append(y)
    segments=[]
    for groups,swap in ((horizontal,False),(vertical,True)):
        for fixed,values in groups.items():
            values.sort();start=previous=values[0]
            for v in values[1:]+[None]:
                if v is not None and v==previous+1:previous=v;continue
                a,b=(start*cell,fixed*cell),((previous+1)*cell,fixed*cell)
                if swap:a,b=(a[1],a[0]),(b[1],b[0])
                segments.append((a,b))
                if v is not None:start=previous=v
    model._display_outline_key=key;model._display_outline=segments
    return segments
