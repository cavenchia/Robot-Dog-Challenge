"""Picture of the scene room models (rooms.py), seen from the open side of their dead-end cell.

  python3 tools/sim_preview/room_models_png.py rooms.png
"""
import os
import sys, numpy as np
sys.path[:0]=[os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src', 'lite3_gazebo_sim')]
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from lite3_gazebo_sim.rooms import ROOMS, PANEL_U

def box(ax, c, s, col, alpha=1.0, ec='#333'):
    x,y,z=c; dx,dy,dz=[v/2 for v in s]
    V=np.array([[x+a*dx,y+b*dy,z+e*dz] for a in(-1,1) for b in(-1,1) for e in(-1,1)])
    F=[[0,1,3,2],[4,5,7,6],[0,1,5,4],[2,3,7,6],[0,2,6,4],[1,3,7,5]]
    c4=(*col[:3],alpha)
    for f in F: FACES.append((V[f],c4))

FACES=[]
rgb=lambda c: tuple(float(v) for v in c.split()[:3])
fig=plt.figure(figsize=(18,5),dpi=140)
for i,(name,parts) in enumerate(ROOMS.items()):
    ax=fig.add_subplot(1,5,i+1,projection='3d'); FACES.clear()
    # u -> x (into the cell), v -> y, z up; cell 1 m, platform 10 cm, walls 0.6 m from the ground
    box(ax,(0.5,0,0.05),(1.0,1.0,0.1),(0.96,0.94,0.90))
    box(ax,(-0.025,0,0.3),(0.05,1.05,0.6),(0.86,0.86,0.84),alpha=0.5)
    for sg in(1,-1): box(ax,(0.5,sg*0.5,0.3),(1.0,0.05,0.6),(0.86,0.86,0.84),alpha=0.12)
    for pn,s,(u,v,z),col in parts: box(ax,(u,v,0.1+z),s,rgb(col))
    u=PANEL_U[name]+0.006
    box(ax,(u,0,0.40),(0.01,0.40,0.30),(0.95,0.55,0.10)); box(ax,(u+0.006,0,0.40),(0.004,0.10,0.22),(0.2,0.2,0.6))
    # a Lite3-sized box at the doorway for scale (0.61 x 0.37 x 0.4)
    box(ax,(1.40,0.62,0.2),(0.6,0.37,0.4),(0.35,0.35,0.38),alpha=0.5)
    ax.add_collection3d(Poly3DCollection([f for f,_ in FACES],facecolors=[c for _,c in FACES],edgecolor='#333',lw=0.3))
    ax.set_xlim(-0.1,1.7); ax.set_ylim(-0.6,1.0); ax.set_zlim(0,0.9)
    ax.set_box_aspect((1.8,1.8,1.0)); ax.view_init(elev=22,azim=-30); ax.set_axis_off()
    ax.set_title(name,fontsize=12,weight='bold')
fig.suptitle('Scene room models (same model reused on every course). Seen from the open side; grey box = Lite3 for scale; orange panel = survivor.',fontsize=10,y=0.06)
fig.subplots_adjust(left=0,right=1,top=0.92,bottom=0.05,wspace=-0.05)
fig.savefig(sys.argv[1])
