"""regions.py BOARD OUT.json : nets with two pads or more, grouped by the middle of their pads on a 3 x 2 grid of the board (a net that spans more than 85 mm is board-wide); run from the data repository root"""
import sys, os, json, math, collections
board=sys.argv[1]; out_path=sys.argv[2]; router=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'pipeline', 'rescue_router.py')
source=open(router,encoding='utf-8').read().split('\nrebuild_tree()\nreport = {')[0]
sys.argv=[router, board, os.devnull, '--trunks', 'rules/power_trunks.json']; env={'__name__':'load','__file__':router}; exec(compile(source, router, 'exec'), env)
pads=collections.defaultdict(list)
for it in env['items']:
    if it.alive and it.kind=='pad' and it.net: c=it.geom.centroid; pads[it.net].append((c.x,c.y))
allx=[q[0] for p in pads.values() for q in p]; ally=[q[1] for p in pads.values() for q in p]
XS=[min(allx)+(max(allx)-min(allx))*k/3 for k in range(4)]; YS=[min(ally)+(max(ally)-min(ally))*k/2 for k in range(3)]; names={(0,0):'A 左上',(1,0):'B 中上',(2,0):'C 右上',(0,1):'D 左下',(1,1):'E 中下',(2,1):'F 右下'}
out=collections.defaultdict(list)
for net,p in pads.items():
    if len(p)<2: continue
    xs=[q[0] for q in p]; ys=[q[1] for q in p]; span=math.hypot(max(xs)-min(xs), max(ys)-min(ys)); cx=sum(xs)/len(xs); cy=sum(ys)/len(ys)
    if span>85: out['G 跨区'].append(net); continue
    i=min(2,max(0,sum(cx>v for v in XS[1:3]))); j=0 if cy<YS[1] else 1; out[names[(i,j)]].append(net)
json.dump({k:sorted(v) for k,v in out.items()}, open(out_path,'w',encoding='utf-8'), ensure_ascii=False, indent=1)
print({k:len(v) for k,v in sorted(out.items())}, 'total', sum(len(v) for v in out.values()))
