#!/usr/bin/env python3
"""A simulated Mini walks while friction grows in its left knee. When is the wear noticed, and are healthy joints blamed?"""
import sys
from pathlib import Path
HERE=Path(__file__).resolve().parent; sys.path[:0]=[str(HERE.parents[1]/"python"),str(HERE)]
from xivix.sim import Sim; from model import HealthModel,JOINTS; import numpy as np, json
# 3 s windows stand in for the 30 s windows of the live system, to keep the run short
s=Sim('mini',seed=9); s.stand_up(); h=HealthModel(); k=JOINTS.index('l_knee'); first=None; false=0; log=[]
for w in range(95):
    if w>=45: s.extra_friction[k]=0.0035*(w-45)*s.stall[k]     # slowly seizing knee, up to 17 % of stall
    L,T=[],[]
    s.walk(.06,0,.15,3.0,lambda q:(L.append(q.ctl.drag),T.append(q.temp.copy())) if q.n%50==0 else None)
    if not s.upright: print('fell',w); break
    o=h.update(h.window(L,T))
    bad=[x['joint'] for x in o if x['status'] in('wear','replace')]
    if any(b!='l_knee' for b in bad): false+=1
    if 'l_knee' in bad and first is None: first=(w,round(float(s.extra_friction[k]/s.stall[k]),3))
    if w%10==0: print(w,o[k]['score'],o[k]['health'],bad)
r=dict(baseline_windows=20,healthy_windows=45,detected_window=first and first[0],friction_at_detection_fraction_of_stall=first and first[1],false_alarm_windows=false,still_walking=bool(s.upright),window_seconds=3)
print(r); json.dump(r,open(HERE/'report.json','w'),indent=1)
