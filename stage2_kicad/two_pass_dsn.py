"""Two-pass routing helpers for Freerouting (plain python, works on the DSN text written by stage2c_dsn.py).
Pass 1 routes only the critical, block-internal nets (power loops, gate drive, current sense, decoupling, filters):
    python two_pass_dsn.py critical full.dsn critical.dsn [constraints.json]
  moves every other net into a copy of its net class named <class>_later (same width / clearance rules, class_class
  rules duplicated for every combination) and writes critical.dsn.later_classes = the comma list to pass to Freerouting
  as "-inc <list>" (ignore these classes). The deferred nets keep their pins and their clearance classes, so pass-1
  copper respects e.g. the 3 mm mains clearance to their pads (emptying their pins made them 0.2 mm Default pads).
Pass 2 routes the rest around the pass-1 copper, which must not move:
    python two_pass_dsn.py protect full_with_pass1_wiring.dsn out.dsn
  marks every wire and via already in the (wiring ...) section as (type protect).
Critical nets = nets of the same-net pairs in rules/placement_constraints.json plus the power-loop nets below, plus the nets of the route feedback
(env EXTRA_CRITICAL_NETS, comma list: nets that broke the detour / via limits C12 / C13 in the previous routed board, so that the next route lays them
first on the free board instead of last around everything else), minus the ground planes (PGND / SGND go to the In1 planes through vias; env PASS1_PLANE_NETS brings some of them back) and nets with
more than MAX_PINS pins."""
import sys, re, json, os

POWER_LOOP_NETS = {'$2N4276', '$2N3081', '$2N3095', '$2N3103', '$2N3091', '$2N4274', '$2N4535', 'NS+', '$2N4696', '$2N4588',
                   '$2N4258', 'I_SHUNT', 'I_A', 'I_B', '$2N3080', '$2N4537'}
EXCLUDED = {'PGND', 'SGND'}
MAX_PINS = 16

def net_blocks(text):
    """yield (start, end, name, pins_start, pins_end) for every (net NAME (pins ...)) in the network section"""
    network = text.index('(network')
    for match in re.finditer(r'\(net\s+("[^"]+"|\S+)\s*\(pins', text[network:]):
        start = network + match.start()
        pins_start = network + match.end()
        pins_end = text.index(')', pins_start)
        yield start, match.group(1).strip('"'), pins_start, pins_end

def critical(source, destination, constraints_path):
    text = open(source, encoding='utf-8').read()
    nets = set(POWER_LOOP_NETS)
    pin_count, pad_net = {}, {}
    for start, name, pins_start, pins_end in net_blocks(text):
        pins = text[pins_start:pins_end].split(); pin_count[name] = len(pins)
        for pin in pins: pad_net[pin.replace('-', '.', 1)] = name
    if os.path.exists(constraints_path):
        for pair in json.load(open(constraints_path, encoding='utf-8'))['pairs']:
            a, b = pad_net.get(pair['a']), pad_net.get(pair['b'])
            if a and a == b: nets.add(a)
    feedback = {n for n in os.environ.get('EXTRA_CRITICAL_NETS', '').split(',') if n}
    nets |= feedback
    keep = {n for n in nets if n not in EXCLUDED and pin_count.get(n, 0) <= MAX_PINS}
    # PASS1_PLANE_NETS (comma list, e.g. PGND): ground-plane nets that are routed in pass 1 anyway. Every pad of such a net needs its own via to the plane (1.0 mm
    # for PGND); in pass 2 the signals have filled the free spaces by then (12-06: 10 - 17 unrouted PGND pads per board, all beside decoupling capacitors of the
    # MCU zone), in pass 1 the board is still empty and the vias find their room first.
    plane_first = {n for n in os.environ.get('PASS1_PLANE_NETS', '').split(',') if n and n in pin_count}
    keep |= plane_first
    if plane_first: print(f'plane nets routed in pass 1: {len(plane_first)} ({sum(pin_count[n] for n in plane_first)} pins)')
    if feedback: print(f'route feedback: {len(feedback)} nets asked for, {len(feedback & keep)} routed in pass 1 (the rest is a ground plane net or has more than {MAX_PINS} pins)')
    network = text.index('(network')
    network_end = matching_paren(text, network)
    out, position, later_classes, moved = [], network, [], 0
    for match in re.finditer(r'\(class\s+("[^"]+"|\S+)', text[network:network_end]):
        block_start = network + match.start()
        if block_start < position: continue
        block_end = matching_paren(text, block_start)
        block = text[block_start:block_end + 1]
        name = match.group(1)
        head_end = block.index('(', 1)                       # first nested "(" = start of (circuit ...) / (rule ...)
        tokens = re.findall(r'"[^"]*"|[^\s()]+', block[1:head_end])[2:]   # skip "class" and the class name
        names = [t for t in tokens if t != '""']
        now = [t for t in names if t.strip('"') in keep]
        later = [t for t in names if t.strip('"') not in keep]
        body = block[head_end:]
        new_block = f'(class {name} ' + ' '.join(now) + '\n      ' + body
        if later:
            later_name = name.strip('"') + '_later'
            later_classes.append(later_name); moved += len(later)
            new_block += f'\n    (class {later_name} ' + ' '.join(later) + '\n      ' + body
        out.append(text[position:block_start]); out.append(new_block); position = block_end + 1
    out.append(text[position:])
    text = text[:network] + ''.join(out)
    # duplicate class_class rules for the _later copies
    later_set = set(later_classes)
    def variants(name):
        return [name] + ([name + '_later'] if name + '_later' in later_set else [])
    extra = []
    for match in re.finditer(r'\(class_class \(classes (\S+) (\S+)\) \(rule \(clearance (\d+)\)\)\)', text):
        a, b, value = match.groups()
        for x in variants(a):
            for y in variants(b):
                if (x, y) != (a, b): extra.append(f'    (class_class (classes {x} {y}) (rule (clearance {value})))')
    wiring = text.index('\n  (wiring')
    network_close = text.rindex(')', 0, wiring)
    text = text[:network_close] + '\n'.join(extra) + '\n  ' + text[network_close:]
    open(destination, 'w', encoding='utf-8').write(text)
    open(destination + '.later_classes', 'w', encoding='utf-8').write(','.join(later_classes))
    print(f'critical pass: {len(keep)} nets routed, {moved} nets deferred in {len(later_classes)} _later classes, {len(extra)} extra class_class rules ->', destination)
    print('routed:', ' '.join(sorted(keep)))

def matching_paren(text, start):
    depth = 0
    for index in range(start, len(text)):
        if text[index] == '(': depth += 1
        elif text[index] == ')':
            depth -= 1
            if depth == 0: return index
    raise ValueError('unbalanced parentheses')

def protect(source, destination):
    text = open(source, encoding='utf-8').read()
    wiring = text.index('(wiring')
    wiring_end = matching_paren(text, wiring)
    body = text[wiring:wiring_end + 1]
    out, position, count = [], 0, 0
    for match in re.finditer(r'\((wire|via)\b', body):
        if match.start() < position: continue
        end = matching_paren(body, match.start())
        element = body[match.start():end + 1]
        if re.search(r'\(type\s+\w+\)', element):
            element = re.sub(r'\(type\s+\w+\)', '(type protect)', element)
        else:
            element = element[:-1] + ' (type protect))'
        out.append(body[position:match.start()]); out.append(element); position = end + 1; count += 1
    out.append(body[position:])
    open(destination, 'w', encoding='utf-8').write(text[:wiring] + ''.join(out) + text[wiring_end + 1:])
    print(f'protected {count} wires / vias ->', destination)

if __name__ == '__main__':
    mode = sys.argv[1]
    if mode == 'critical':
        critical(sys.argv[2], sys.argv[3], sys.argv[4] if len(sys.argv) > 4 else os.path.join(os.path.dirname(os.path.abspath(__file__)), '../rules/placement_constraints.json'))
    elif mode == 'protect':
        protect(sys.argv[2], sys.argv[3])
    else:
        raise SystemExit(__doc__)
