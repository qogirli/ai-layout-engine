import sys, json
board, zones_p, vm, FLOORPLAN_PATH, OUT = sys.argv[1:6]
sys.argv = ['x', board, zones_p, vm, '/tmp/_unused.json', '0.8']
exec(open('cpsat_two_stage_place.py').read().split('# ---------------- Stage A')[0])
from PIL import Image, ImageDraw, ImageFont
F = json.load(open(FLOORPLAN_PATH))['zones_mm']
S_ = 7; pad = 30
W, H = int((BX1-BX0)*S_)+2*pad, int((BY1-BY0)*S_)+2*pad+40
f1 = ImageFont.truetype('/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc', 15); f2 = ImageFont.truetype('/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc', 12)
def T(x, y): return ((x-BX0)*S_+pad, (y-BY0)*S_+pad)
names = {'Z1_ACInput_EMI':'Z1 交流输入/EMI','Z2_Heater':'Z2 加热','Z3_Rectifier_Bus':'Z3 整流/母线','Z4_IPM_Motor':'Z4 IPM/电机','Z5_FlybackPrimary':'Z5 反激初级','PE_Terminals':'PE 端子','Z6_IsolatedSecondary':'Z6 隔离次级','Barrier_Straddle':'隔离带','Z7_LowVoltagePower':'Z7 低压电源','Z8_MCU_Analog':'Z8 MCU/模拟'}
cols = {'M':(255,225,215),'P':(215,255,215),'S':(210,235,255),'B':(225,225,225),'L':(225,255,225),'A':(220,230,255)}
im = Image.new('RGB', (W, H), 'white'); d = ImageDraw.Draw(im)
d.rectangle([T(BX0,BY0), T(BX1,BY1)], outline='black', width=3)
for z, r in F.items():
    za = (r[2]-r[0])*(r[3]-r[1]); a = area[z]/Q/Q; fl = flex[z]/Q/Q
    n = sum(1 for k in comps if zone_of[k]==z); nb = sum(1 for k in comps if zone_of[k]==z and can_bottom(k))
    d.rectangle([T(r[0],r[1]), T(r[2],r[3])], fill=cols[ZD[z]], outline=(90,90,90), width=2)
    x, y = T(r[0]+1, r[1]+1)
    d.text((x, y), names[z], fill='black', font=f1)
    d.text((x, y+19), f'{r[2]-r[0]:.0f}×{r[3]-r[1]:.0f} = {za:.0f} mm²', fill=(60,60,60), font=f2)
    d.text((x, y+34), f'只能顶层 {a:.0f} ({a/za*100:.0f}%)', fill=(170,0,0), font=f2)
    d.text((x, y+49), f'可放底层 {nb}/{n} 件 {fl:.0f}', fill=(0,100,0), font=f2)
for h, p in holes.items():
    d.ellipse([T(p['x']-5.5,p['y']-5.5), T(p['x']+5.5,p['y']+5.5)], outline=(120,120,120), width=2)
d.text((pad, H-38), '红字 = 只能放顶层的面积（插件/高压/发热/连接器/散热片，含器件间距）  绿字 = 可放底层的低压贴片', fill='black', font=f2)
im.save(OUT); print('ok')
