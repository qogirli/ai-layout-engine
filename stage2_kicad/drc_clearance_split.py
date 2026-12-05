"""Split KiCad DRC clearance violations into 'inside one footprint' and 'between footprints'.
usage: python drc_clearance_split.py drc.json"""
import sys, json, re, collections
report = json.load(open(sys.argv[1], encoding='utf-8'))
inside, between = collections.Counter(), []
for violation in report['violations']:
    if violation['type'] != 'clearance':
        continue
    owners = []
    for item in violation['items']:
        match = re.search(r'(?:of|的)\s*([A-Z]+[0-9]+)|([A-Z]+[0-9]+)\s*的', item['description'])
        owners.append(next((g for g in (match.groups() if match else ()) if g), item['description'][:30]))
    if len(set(owners)) == 1:
        inside[owners[0]] += 1
    else:
        between.append((violation['description'][:70], [i['description'][:45] for i in violation['items']]))
print('inside one footprint:', sum(inside.values()), dict(inside))
print('between footprints:', len(between))
for line in between[:40]:
    print('  ', line)
