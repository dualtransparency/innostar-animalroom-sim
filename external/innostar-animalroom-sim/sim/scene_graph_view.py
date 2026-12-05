"""Interactive 2-D graph of the 3-D scene's real semantic entities and relations.

Local context is readable by default; ALL exposes every node. Runtime current
and next IDs are separate from the static graph, never written into the assets.
"""
import math
import numpy as np
from PIL import Image, ImageDraw, ImageFont

class SceneGraphView:
    def __init__(self, graph=None):
        graph=graph or {'nodes':[],'edges':[]}
        self.nodes={n['id']:n for n in graph['nodes']};self.edges=graph['edges']
        self.parents={e['target']:e['source'] for e in self.edges if e['relation']=='contains'}
        # Layout parents follow actual semantic attachments. The original
        # edge list/direction remains untouched for drawing and selection.
        for e in self.edges:
            if e['relation'] in ('occupies','mounted_on'):self.parents.setdefault(e['source'],e['target'])
            elif e['relation']=='observes':self.parents[e['source']]=e['target']
        self.current=self.next=self.selected=None;self.target=None;self.next_target=None;self.space=None
        self.full=False;self.auto_focus=True;self.center=np.zeros(2);self.zoom=1.
        self.positions={};self.visible=set();self.hitboxes={};self.size=(350,170);self.completed=set()
        self._signature=None;self._fonts={}

    def set_context(self, *, current=None, next_node=None, target=None, next_target=None, space=None, completed=()):
        self.current=current;self.next=next_node;self.target=target;self.next_target=next_target;self.space=space
        self.completed=set(completed)
        signature=(current,next_node,target,next_target,space,self.full)
        if signature!=self._signature:
            self._signature=signature;self._layout()

    def _layout(self):
        if self.full:
            children={}
            for child,parent in self.parents.items():children.setdefault(parent,[]).append(child)
            positions={};leaf=0;visiting=set()
            def place(n,depth):
                nonlocal leaf
                if n in visiting or n in positions:return
                visiting.add(n)
                kids=sorted(children.get(n,[]))
                for c in kids:place(c,depth+1)
                if kids:y=float(np.mean([positions[c][1] for c in kids if c in positions]))
                else:y=leaf*60.;leaf+=1
                positions[n]=np.array([depth*185.,y]);visiting.remove(n)
            for n in sorted(self.nodes):
                if n not in self.parents:place(n,0)
            for n in sorted(self.nodes):
                if n not in positions:place(n,0)
            # Radial tree avoids a 20,000-pixel-tall strip when all 604 nodes
            # are fitted in the small graph viewport.
            span=max(60.,leaf*60.)
            self.positions={n:np.array([math.cos(2*math.pi*p[1]/span),math.sin(2*math.pi*p[1]/span)])*(p[0]/185*150.) for n,p in positions.items()}
            self.visible=set(positions)
        else:
            visible={v for v in [self.current,self.next,self.space,'robot'] if v in self.nodes}
            for cid in [self.target,self.next_target]:
                if cid not in self.nodes:continue
                node=self.nodes[cid];visible.add(cid)
                for key in ['cage_unit_id','room_id']:
                    if node.get(key) in self.nodes:visible.add(node[key])
                for prefix in ['OBS-','SIM-']:
                    if prefix+cid in self.nodes:visible.add(prefix+cid)
            for e in self.edges:
                if e['relation']=='opens_into' and e['source'] in visible:visible.add(e['target'])
            layers={}
            ranks={'robot':-1,'room':0,'corridor':0,'anteroom':0,'door':1,'cage_unit':1,'compartment':2,'observation_anchor':3,'simulated_animal':3}
            for n in visible:layers.setdefault(ranks.get(self.nodes[n]['type'],0),[]).append(n)
            self.positions={}
            for rank,ids in layers.items():
                for i,n in enumerate(sorted(ids)):
                    self.positions[n]=np.array([rank*180.,(i-(len(ids)-1)/2)*80.])
            self.visible=visible

    def focus(self):self.auto_focus=True
    def toggle_full(self):
        self.full=not self.full;self._signature=None;self._layout();self.focus()
    def fit(self):
        if not self.positions:return
        # ALL + AUTO follows the highlighted neighborhood without discarding
        # other nodes; ALL + FREE can zoom out to the full 604-node graph.
        points=np.array(list(self.positions.values()))
        if self.full and self.auto_focus:
            wanted={n for n in (self.current,self.next,self.target,self.next_target) if n in self.positions}
            wanted|={self.parents[n] for n in list(wanted) if n in self.parents}
            if wanted:points=np.array([self.positions[n] for n in wanted])
        low=points.min(0)-[125,38];high=points.max(0)+[125,38]
        self.center=(low+high)/2
        self.zoom=float(np.clip(min((self.size[0]-12)/(high[0]-low[0]),(self.size[1]-12)/(high[1]-low[1])),.004,2.))
    def show_all(self):
        self.full=True;self._layout();self.auto_focus=False;self.fit()
    def pan(self,dx,dy):
        self.auto_focus=False;self.center-=np.array([dx,dy])/self.zoom
    def zoom_at(self,factor,x,y):
        self.auto_focus=False;cursor=np.array([x,y])-np.array(self.size)/2
        before=self.center+cursor/self.zoom
        self.zoom=float(np.clip(self.zoom*factor,.004,5.))
        self.center=before-cursor/self.zoom
    def screen(self,n):return (self.positions[n]-self.center)*self.zoom+np.array(self.size)/2
    def pick(self,x,y):
        self.selected=next((n for n,(a,b,c,d) in reversed(list(self.hitboxes.items())) if a<=x<=c and b<=y<=d),None)
        return self.selected
    def font(self,size):
        if size not in self._fonts:
            try:self._fonts[size]=ImageFont.truetype('DejaVuSans.ttf',size)
            except OSError:self._fonts[size]=ImageFont.load_default()
        return self._fonts[size]
    def render(self,width,height):
        self.size=(width,height)
        if self.auto_focus:self.fit()
        im=Image.new('RGB',(width,height),(13,24,31));draw=ImageDraw.Draw(im)
        self.hitboxes={}
        if not self.positions:
            draw.text((12,12),'Waiting for scene graph...',font=self.font(11),fill='#c1d8dc');return np.asarray(im)
        points={n:self.screen(n) for n in self.positions}
        for e in self.edges:
            a,b=e['source'],e['target']
            if a in points and b in points:
                start,end=points[a],points[b]
                draw.line([tuple(start),tuple(end)],fill=(60,92,106),width=1)
                delta=end-start;length=np.linalg.norm(delta)
                if length>14:
                    unit=delta/length;tip=(start+end)/2;normal=np.array([-unit[1],unit[0]])
                    draw.polygon([tuple(tip),tuple(tip-unit*5+normal*2),tuple(tip-unit*5-normal*2)],fill=(85,126,140))
        # Base position is a runtime relation, not a fabricated static edge.
        if 'robot' in points and self.space in points:
            a,b=points['robot'],points[self.space]
            for t in np.arange(0,1,.15):draw.line([tuple(a+(b-a)*t),tuple(a+(b-a)*min(1,t+.08))],fill='#71d6ce',width=2)
        for n,p in points.items():
            if not (-100<p[0]<width+100 and -25<p[1]<height+25):continue
            color=(40,67,79);outline=(88,131,147)
            if n in self.completed:color=(31,84,61)
            if n==self.next:color=(132,86,29);outline=(255,190,71)
            if n==self.current:color=(20,105,113);outline=(94,245,224)
            if n==self.selected:outline=(244,150,239)
            if self.zoom<.12:
                radius=4 if n in (self.current,self.next,self.selected) else 2
                draw.ellipse((p[0]-radius,p[1]-radius,p[0]+radius,p[1]+radius),fill=outline)
                self.hitboxes[n]=(p[0]-5,p[1]-5,p[0]+5,p[1]+5);continue
            font=self.font(max(8,min(13,int(12*self.zoom))))
            label=n;tw=draw.textlength(label,font=font);bw=max(35,tw+10);bh=20
            rect=(p[0]-bw/2,p[1]-bh/2,p[0]+bw/2,p[1]+bh/2)
            draw.rounded_rectangle(rect,radius=4,fill=color,outline=outline,width=2 if n in (self.current,self.next,self.selected) else 1)
            draw.text((p[0],p[1]),label,font=font,anchor='mm',fill='#e0f0f2');self.hitboxes[n]=rect
        return np.asarray(im)
