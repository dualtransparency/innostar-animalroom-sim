"""Ground-truth evaluation and route plots (not used by the localizer)."""
import math
import numpy as np
from .agents import Pose

def truth_pose(model, data, body_id):
    rotation=data.xmat[body_id].reshape(3,3)
    return Pose(float(data.xpos[body_id,0]),float(data.xpos[body_id,1]),
                math.atan2(rotation[1,0],rotation[0,0]))

def save_plot(world,trace,targets,path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig,axis=plt.subplots(figsize=(12,9))
    for rect in world.rectangles:
        axis.add_patch(Rectangle(rect[:2],rect[2]-rect[0],rect[3]-rect[1],color='#536575',alpha=.65))
    if trace:
        values=np.asarray(trace)
        axis.plot(values[:,1],values[:,2],color='#008dba',lw=1.4,label='MuJoCo actual trajectory')
        axis.plot(values[:,4],values[:,5],color='#ec7647',lw=.8,alpha=.8,label='Wheel odometry + LiDAR estimate')
        axis.scatter(values[0,1],values[0,2],marker='*',color='#0a885c',s=100,label='Spawn')
    shown=set()
    for t in targets:
        if t['cage_id'] in shown:continue
        shown.add(t['cage_id']);x,y=t['approach'][:2]
        axis.scatter(x,y,s=16,color='#8a40a8');axis.annotate(t['cage_id'],(x,y),fontsize=5,xytext=(3,3),textcoords='offset points')
    axis.set(xlim=world.bounds[[0,2]],ylim=world.bounds[[1,3]],xlabel='World X (m)',ylabel='World Y (m)',title='Animal room semantic inspection')
    axis.set_aspect('equal');axis.grid(alpha=.15)
    if trace:axis.legend(loc='upper right')
    fig.tight_layout();fig.savefig(path,dpi=160);plt.close(fig)
