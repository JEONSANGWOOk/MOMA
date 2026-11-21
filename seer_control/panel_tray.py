"""Six-pocket AMR deck tray aligned to the recorded put/wait/lift pose."""
import math
from functools import lru_cache
from .geometry3d import transform,multiply,box

# User dimensions: centre the 550 x 360 mm tray on the existing upper
# plate, bounds X[-.36,.13], Y[-.232,.232]. No real teaching changes.
FLOOR_Z=.5842287325
DECK_Z=.574
TRAY_WIDTH=.360
TRAY_DEPTH=.550
TRAY_CENTER=(-.115,0.)
TRAY_X_MIN=TRAY_CENTER[0]-TRAY_WIDTH/2
TRAY_X_MAX=TRAY_CENTER[0]+TRAY_WIDTH/2
TRAY_Y_MIN=TRAY_CENTER[1]-TRAY_DEPTH/2
TRAY_Y_MAX=TRAY_CENTER[1]+TRAY_DEPTH/2
POCKET_LENGTH=.180
POCKET_WIDTH=.090
# Repeated measured put/wait/lift cup centre, AMR-local. Slot 3 is the
# upper right pocket (arm side); layout reads 1,2,3 / 4,5,6 from above.
PLACEMENT_CENTER=(-.032593395439146,.149520357426625)
FIRST_SLOT=PLACEMENT_CENTER  # compatibility name: rightmost upper anchor
PITCH_X=.100
# Mirror the lower row about the tray's long-axis centre for equal end margins.
PITCH_Y=2*(PLACEMENT_CENTER[1]-TRAY_CENTER[1])
FIRST_CORNER_OFFSET_LONG=TRAY_Y_MAX-(FIRST_SLOT[1]+POCKET_LENGTH/2)
FIRST_CORNER_OFFSET_SHORT=TRAY_X_MAX-(FIRST_SLOT[0]+POCKET_WIDTH/2)


def slots(base):
    result=[]
    for row in range(2):
        for col in range(3):
            number=row*3+col+1
            x=PLACEMENT_CENTER[0]-(2-col)*PITCH_X
            y=PLACEMENT_CENTER[1]-row*PITCH_Y
            result.append(dict(id=f'amr-tray-{row}-{col}',number=number,matrix=multiply(base,transform((x,y,FLOOR_Z),(0,0,math.pi/2))),size=(POCKET_LENGTH,POCKET_WIDTH)))
    return result


def number_geometry(number):
    # Small embossed digits are geometry, so Python and Isaac show the same IDs.
    patterns={1:'bc',2:'abged',3:'abgcd',4:'fgbc',5:'afgcd',6:'afgecd'}
    segments={'a':(0,.009,.012,.0015),'g':(0,0,.012,.0015),'d':(0,-.009,.012,.0015),
              'f':(-.006,.0045,.0015,.009),'b':(.006,.0045,.0015,.009),
              'e':(-.006,-.0045,.0015,.009),'c':(.006,-.0045,.0015,.009)}
    return [(box((w,h,.0005)),transform((x,y,.003))) for key in patterns[number] for x,y,w,h in [segments[key]]]


def chamfered_plate(width,depth,height,corner=.012):
    x,y=width/2,depth/2;c=min(corner,x/2,y/2)
    ring=[(-x+c,-y),(x-c,-y),(x,-y+c),(x,y-c),(x-c,y),(-x+c,y),(-x,y-c),(-x,-y+c)]
    bottom=[(a,b,-height/2) for a,b in ring];top=[(a,b,height/2) for a,b in ring];faces=[]
    for i in range(1,7):faces.extend([(top[0],top[i],top[i+1]),(bottom[0],bottom[i+1],bottom[i])])
    for i in range(8):
        j=(i+1)%8;faces.extend([(bottom[i],bottom[j],top[j]),(bottom[i],top[j],top[i])])
    return faces


@lru_cache(maxsize=1)
def geometry():
    cx,cy=TRAY_CENTER;width,depth=TRAY_WIDTH,TRAY_DEPTH
    parts=[('floor',chamfered_plate(width,depth,.006),transform((cx,cy,FLOOR_Z-.003)),'#151b1e')]
    # Low black thermoformed perimeter rather than a silver divided box.
    for side in (-1,1):
        parts.append((f'edge-x-{side}',box((.004,depth-.024,.009)),transform((cx+side*(width/2-.004),cy,FLOOR_Z+.0045)),'#293237'))
        parts.append((f'edge-y-{side}',box((width-.024,.003,.009)),transform((cx,cy+side*(depth/2-.003),FLOOR_Z+.0045)),'#293237'))
    for i,slot in enumerate(slots(transform())):
        matrix=slot['matrix']
        for j,(digit,local) in enumerate(number_geometry(slot['number'])):
            parts.append((f'number-{slot["number"]}-{j}',digit,multiply(matrix,multiply(transform((.067,0,0)),local)),'#9fa8ad'))
        parts.append((f'pocket-{i}',chamfered_plate(POCKET_LENGTH,POCKET_WIDTH,.001,.009),multiply(matrix,transform((0,0,.0005))),'#080e12'))
        for side in (-1,1):
            parts.append((f'long-rim-{i}-{side}',box((POCKET_LENGTH-.012,.0025,.005)),multiply(matrix,transform((0,side*(POCKET_WIDTH/2+.00125),.0025))),'#333c41'))
            parts.append((f'end-rim-{i}-{side}',box((.0025,POCKET_WIDTH-.012,.005)),multiply(matrix,transform((side*(POCKET_LENGTH/2+.00125),0,.0025))),'#333c41'))
            parts.append((f'finger-recess-{i}-{side}',chamfered_plate(.020,.027,.001,.005),multiply(matrix,transform((side*.061,0,.001))),'#080e12'))
        for j,x in enumerate((-.047,0.,.047)):
            parts.append((f'rib-{i}-{j}',box((.003,.067,.0015)),multiply(matrix,transform((x,0,.0015))),'#273137'))
        parts.append((f'panel-stop-{i}',box((.120,.002,.003)),multiply(matrix,transform((0,-.038,.002))),'#293237'))
    for x in (-width*.40,width*.40):
        for y in (-depth*.40,depth*.40):
            height=max(.001,FLOOR_Z-.006-DECK_Z)
            parts.append((f'foot-{x}-{y}',box((.018,.018,height)),transform((cx+x,cy+y,DECK_Z+height/2)),'#20272b'))
    return parts
