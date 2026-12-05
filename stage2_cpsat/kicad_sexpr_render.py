import re, sys, json, math
from PIL import Image, ImageDraw, ImageFont
def tok(s):
    for m in re.finditer(r'\(|\)|"(?:[^"\\]|\\.)*"|[^\s()]+', s):
        yield m.group(0)
def parse(s):
    st=[[]]
    for t in tok(s):
        if t=='(': st.append([])
        elif t==')': x=st.pop(); st[-1].append(x)
        else: st[-1].append(t.strip('"') if t.startswith('"') else t)
    return st[0][0]
def find(n,key): return [c for c in n if isinstance(c,list) and c and c[0]==key]
def board(path):
    root=parse(open(path,encoding='utf-8').read())
    fps=[]
    for fp in find(root,'footprint'):
        at=find(fp,'at')[0]; x,y=float(at[1]),float(at[2]); r=float(at[3]) if len(at)>3 else 0
        layer=find(fp,'layer')[0][1]
        ref=next((p[2] for p in find(fp,'property') if p[1]=='Reference'),'?')
        rect=None
        for fr in find(fp,'fp_rect'):
            if find(fr,'layer')[0][1].endswith('CrtYd'):
                s=find(fr,'start')[0]; e=find(fr,'end')[0]
                rect=(float(s[1]),float(s[2]),float(e[1]),float(e[2]))
        nets=set()
        for pd in find(fp,'pad'):
            for n in find(pd,'net'):
                nets.add(n[-1])
        fps.append(dict(ref=ref,x=x,y=y,r=r,layer=layer,rect=rect,nets=nets))
    edges=[]
    for g in find(root,'gr_line')+find(root,'gr_arc'):
        if find(g,'layer')[0][1]=='Edge.Cuts':
            s=find(g,'start')[0]; e=find(g,'end')[0]; edges.append((float(s[1]),float(s[2]),float(e[1]),float(e[2])))
    return fps,edges
def corners(f):
    x0,y0,x1,y1=f['rect'] if f['rect'] else (-1,-1,1,1)
    a=-math.radians(f['r'])  # kicad: rotation CCW, y down
    pts=[]
    for px,py in ((x0,y0),(x1,y0),(x1,y1),(x0,y1)):
        pts.append((f['x']+px*math.cos(a)-py*math.sin(a), f['y']+px*math.sin(a)+py*math.cos(a)))
    return pts
if __name__=='__main__':
    path,out=sys.argv[1],sys.argv[2]
    tr=json.load(open(sys.argv[3]))['forward']; zones=json.load(open(sys.argv[4]))
    fps,edges=board(path)
    xs=[e[0] for e in edges]+[e[2] for e in edges]; ys=[e[1] for e in edges]+[e[3] for e in edges]
    X0,Y0,X1,Y1=min(xs),min(ys),max(xs),max(ys); S=9; pad=20
    W,H=int((X1-X0)*S)+2*pad,int((Y1-Y0)*S)+2*pad
    im=Image.new('RGB',(W,H),'white'); d=ImageDraw.Draw(im)
    font=ImageFont.truetype('/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc',11)
    P=lambda x,y:((x-X0)*S+pad,(y-Y0)*S+pad)
    mil2mm=lambda xm,ym:(tr['scale']*xm+tr['x_offset_mm'], -tr['scale']*ym+tr['y_offset_mm'])
    cols={'Z1':(255,220,220),'Z2':(255,235,200),'Z3':(255,250,200),'Z4':(230,220,255),'Z5':(255,210,240),'PE':(210,255,210),'Z6':(200,240,255),'Ba':(200,200,200),'Z7':(225,255,225),'Z8':(220,235,255)}
    for z,v in zones.items():
        x1,y1,x2,y2=v['rect_mil']; a=P(*mil2mm(x1,y2)); b=P(*mil2mm(x2,y1))
        d.rectangle([a,b],outline=(150,150,150)); d.text((a[0]+3,a[1]+2),z,fill=(120,120,120),font=font)
    for e in edges: d.line([P(e[0],e[1]),P(e[2],e[3])],fill='black',width=2)
    zof={r:z for z,v in zones.items() for r in v['refs']}
    import collections
    for f in fps:
        pts=[P(*p) for p in corners(f)]
        z=zof.get(f['ref'],'??')[:2]
        nets=f['nets']
        if nets & {'SGND','+24V_OUT','RS485_A','RS485_B','VISOUT'}: c=(0,120,255)
        elif nets & {'AC_L','AC_N','PL','PN','PL1','HEAT_L','HEAT_N','VBUS1','U','V','W'}: c=(220,0,0)
        elif 'PE' in nets: c=(0,160,0)
        else: c=(60,60,60)
        d.polygon(pts,fill=cols.get(z,(240,240,240)),outline=c)
        if f['layer']!='F.Cu': d.line([pts[0],pts[2]],fill='magenta',width=2)
        cx=sum(p[0] for p in pts)/4; cy=sum(p[1] for p in pts)/4
        d.text((cx-8,cy-6),f['ref'],fill=c,font=font)
    im.save(out); print(out,len(fps))
