"""Count KiCad DRC unconnected items per net (and per footprint) from a kicad-cli DRC json report.
usage: python drc_unrouted_by_net.py drc.json"""
import sys, json, re, collections
report = json.load(open(sys.argv[1], encoding='utf-8'))
by_net, by_footprint = collections.Counter(), collections.Counter()
for item in report.get('unconnected_items', []):
    descriptions = [part['description'] for part in item['items']]
    nets = {match for text in descriptions for match in re.findall(r'\[([^\]]+)\]', text)}
    for net in nets or {'?'}:
        by_net[net] += 1
    for text in descriptions:
        match = re.search(r'([A-Z]+[0-9]+)\s*(?:的|pad)', text) or re.search(r'of ([A-Z]+[0-9]+)', text)
        if match:
            by_footprint[match.group(1)] += 1
print('unconnected items:', len(report.get('unconnected_items', [])))
print('by net:', by_net.most_common(40))
print('by footprint:', by_footprint.most_common(30))
