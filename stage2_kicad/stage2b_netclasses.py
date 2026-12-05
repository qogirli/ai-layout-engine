"""Create explicit 2B trial-routing net classes in a KiCad project."""
import json,sys,copy
from pathlib import Path
out=Path(sys.argv[1]); src=Path('stage2_kicad/stage2b_project_template.kicad_pro'); data=json.loads(src.read_text(encoding='utf-8-sig')); template=data['net_settings']['classes'][0]
spec={'Default':(.25,.2,.6,.3),'Mains':(4,3,1,.5),'ProtectiveEarth':(3,3,1,.5),'DirectCurrentBus':(3,2.5,1,.5),'PGND':(1,.25,1,.5),'PowerRail':(.8,.25,1,.5),'LogicRail':(.5,.2,1,.5),'ShuntKelvin':(.3,.2,.6,.3)}
classes=[]
for i,(name,(width,clearance,via,drill)) in enumerate(spec.items()):
 c=copy.deepcopy(template);c.update(name=name,track_width=width,clearance=clearance,via_diameter=via,via_drill=drill,priority=(2147483647 if name=='Default' else i));classes.append(c)
members={'Mains':['AC_L','$2N4377','AC_N','PL','PN','PL1','HEAT_L','HEAT_N'],'ProtectiveEarth':['PE'],'DirectCurrentBus':['VBUS1','U','V','W','$2N4276'],'PGND':['PGND'],'PowerRail':['+24V','+15V','MCU_+15V'],'LogicRail':['+5V','VISOUT'],'ShuntKelvin':['I_SHUNT','I_A','I_B']}
ns=data['net_settings'];ns['classes']=classes;ns['netclass_assignments']={};ns['netclass_patterns']=[{'netclass':name,'pattern':net} for name,nets in members.items() for net in nets]
out.write_text(json.dumps(data,indent=2,ensure_ascii=False)+'\n',encoding='utf-8');print('project',out,'classes',len(classes),'explicit nets',sum(map(len,members.values())));print('VISOUT uses explicitly requested LogicRail; other IsolatedSecondary nets default')

