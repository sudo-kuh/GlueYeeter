import sys
from build import *
from zrender import rasterize as R
GREEN, ORANGE, WHITE = "#8fe03c", "#e08a4c", "#f4f4f4"
A, B, T = half(+1), half(-1), trigger(); BT = bottle()
gun = [(A,GREEN),(B,GREEN),(T,ORANGE),(BT,WHITE)]
w = sys.argv[1:]
if "side" in w:    R(gun, "v2_side.png", 0, -90, title="Side A")
if "persp" in w:   R(gun, "v2_persp.png", 15, -60, title="Assembled")
if "inside" in w:  R([(B,GREEN),(T,ORANGE),(pad(),"#4a90d9")], "v2_inside.png", 0, 90, title="Side B inside, trigger at rest")
if "squeeze" in w: R([(B,GREEN),(trigger_at(T,32),ORANGE),(pad_at(pad(),32),"#4a90d9")], "v2_squeeze.png", 0, 90, title="Trigger pulled 32 deg")
if "print" in w:   R([(B.rotate((90,0,0)),GREEN)], "v2_printB.png", 50, -60, title="Side B as printed")
if "stand" in w:
    st, lift = stand(A+B, T)
    pg = [(posed(m).translate((0,0,lift)), c) for m,c in gun]
    R([(st,ORANGE)]+pg, "v2_stand.png", 12, -60, title="On the stand")
    R([(st,ORANGE)], "v2_stand_only.png", 35, -50, title="Stand")
