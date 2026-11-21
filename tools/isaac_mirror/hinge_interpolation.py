"""Compose a leaf about its actual hinge, never lerp pivot-offset translation."""
import math


def multiply(a,b):return [[sum(a[i][k]*b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def compose(hinge,angle_deg,rest):
    angle=math.radians(angle_deg);c,s=math.cos(angle),math.sin(angle)
    rotation=[[c,-s,0.,0.],[s,c,0.,0.],[0.,0.,1.,0.],[0.,0.,0.,1.]]
    return multiply(multiply(hinge,rotation),rest)
