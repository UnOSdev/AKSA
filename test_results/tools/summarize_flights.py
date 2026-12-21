#!/usr/bin/env python3
"""
Rebuild the flight tables from the raw score files in test_results (standard library only).

usage: python3 summarize_flights.py        writes ../flights_summary.md and .csv

The numbers come from eval.json (written by aksa_perception/tools/evaluate_detections.py) and
the sim time range from the matching eval log.
"""
import csv
import json
import os
import re
import statistics

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIZE, YOLO = '02_flights_size_rule/flight_{}/', '06_flights_yolo/{}.'
# id, files, date, classifier, scenario, PX4 log, note
FLIGHTS = [
    ('A', SIZE.format('A'), '2026-11-30', 'size rule', 'aksa_forest', '18_35_19',
     'clean; old position averaging'),
    ('B', SIZE.format('B'), '2026-11-30', 'size rule', 'aksa_forest', '18_43_29',
     'ground station failsafe, search cut short'),
    ('C', SIZE.format('C'), '2026-11-30', 'size rule', 'aksa_forest', '18_51_11',
     'clean; old position averaging'),
    ('D', SIZE.format('D'), '2026-11-30', 'size rule', 'aksa_forest', '18_58_38',
     'Offboard failsafe late in the flight'),
    ('E', SIZE.format('E'), '2026-11-30', 'size rule', 'aksa_forest', '21_10_50',
     'clean, after failsafe fix'),
    ('Y1', YOLO.format('flight2'), '2026-12-01', 'YOLO', 'aksa_forest', '14_52_51',
     'clean; one sim stall, no failsafe'),
    ('Y2', YOLO.format('flight4'), '2026-12-01', 'YOLO', 'aksa_forest', '15_19_04',
     'clean; started by the launch file'),
    ('U1', YOLO.format('unseen1'), '2026-12-01', 'YOLO', 'aksa_forest_unseen', '16_03_04',
     'clean; people never seen in training'),
    ('M1', YOLO.format('mixed1'), '2026-12-02', 'YOLO', 'aksa_forest_mixed', '06_35_57',
     'clean; 6 people (mixed seen/unseen, prone pose), 10 animals'),
]
GROUPS = [('size rule, clean flights', ('A', 'C', 'E')), ('YOLO, aksa_forest', ('Y1', 'Y2')),
          ('YOLO, aksa_forest_unseen', ('U1',)), ('YOLO, aksa_forest_mixed', ('M1',)),
          ('YOLO, all', ('Y1', 'Y2', 'U1', 'M1'))]


def path(prefix, name):
    return os.path.join(ROOT, prefix + name)


def counts(result):
    """Raw counts of one flight."""
    out = {}
    for kind in ('human', 'animal'):
        visits = [v for v in result['visits'] if v['name'].startswith(kind)]
        out[kind + '_passes'] = len(visits)
        out[kind + '_passes_found'] = sum(v['found'] for v in visits)
        out[kind + '_in_view'] = len({v['name'] for v in visits})
        out[kind + '_found'] = len({v['name'] for v in visits if v['found']})
        labelled = [t for t in result['tracks'] if t['label'] == kind]
        out[kind + '_labelled'] = len(labelled)
        out[kind + '_correct'] = sum(bool(t['entity']) and t['entity'].startswith(kind)
                                     for t in labelled)
    out['tracks'] = len(result['tracks'])
    out['false_tracks'] = sum(not t['entity'] for t in result['tracks'])
    kept = {t['id'] for t in result['tracks']}
    out['errors'] = [d['error'] for d in result['detections']
                     if d['error'] is not None and d['id'] in kept]
    return out


def percentile(values, q):
    values = sorted(values)
    i = (len(values) - 1) * q / 100.0
    low = int(i)
    high = min(low + 1, len(values) - 1)
    return values[low] + (values[high] - values[low]) * (i - low)


def ratio(a, b):
    return f'{a}/{b} ({a / b:.0%})' if b else '-'


def cells(c):
    return [
        ratio(c['human_passes_found'], c['human_passes']),
        ratio(c['animal_passes_found'], c['animal_passes']),
        ratio(c['human_correct'], c['human_labelled']),
        ratio(c['animal_correct'], c['animal_labelled']),
        f"{c['false_tracks']} of {c['tracks']}",
        f"{statistics.median(c['errors']):.2f} / {percentile(c['errors'], 90):.2f}",
    ]


def main():
    columns = ['human passes detected', 'animal passes detected', 'human precision',
               'animal precision', 'false tracks', 'position error median / p90 (m)']
    data, rows = {}, []
    for name, prefix, date, classifier, scenario, log, note in FLIGHTS:
        with open(path(prefix, 'eval.json')) as f:
            c = counts(json.load(f))
        with open(path(prefix, 'eval.log')) as f:
            found = re.search(r'sim (\d+)-(\d+) s', f.read())
        data[name] = c
        entities = (f"{c['human_found']}/{c['human_in_view']}",
                    f"{c['animal_found']}/{c['animal_in_view']}")
        rows.append([name, date, classifier, scenario, f'{found[1]}-{found[2]}',
                     *cells(c), *entities, log + '.ulg', note])
    header = ['flight', 'date', 'classifier', 'scenario', 'scored sim s', *columns,
              'people found / in view', 'animals found / in view', 'PX4 log', 'note']
    with open(os.path.join(ROOT, 'flights_summary.csv'), 'w', newline='') as f:
        csv.writer(f).writerows([header, *rows])

    def table(head, body):
        lines = ['| ' + ' | '.join(head) + ' |', '|' + '---|' * len(head)]
        return '\n'.join(lines + ['| ' + ' | '.join(map(str, r)) + ' |' for r in body])

    grouped = []
    for title, members in GROUPS:
        total = {k: sum((data[m][k] for m in members), [] if k == 'errors' else 0)
                 for k in data[members[0]]}
        grouped.append([title, ', '.join(members), *cells(total)])

    resources = []
    for name, prefix, *_ in FLIGHTS:
        file = path(prefix, 'resources.csv')
        if not os.path.isfile(file):
            continue
        with open(file) as f:
            r = [line.strip().split(',') for line in f if line.strip()]
        h, m, s = (int(v) for v in r[-1][4].split(':'))
        # the CPU time counts from the node's start, about as many seconds as the first column
        resources.append([name, max(int(x[3]) for x in r),
                          f'{(h * 3600 + m * 60 + s) / int(r[-1][0]):.0%}',
                          min(int(x[1]) for x in r), min(int(x[2]) for x in r)])

    text = '\n\n'.join([
        '# Flight results (generated by tools/summarize_flights.py)',
        '"Pass": a person or animal is inside the camera frame for at least 1 s, hidden by trees '
        'or not. "Detected": a report within 5 m of it during the pass. Precision: reports of a '
        'class (one per track) that are really that class. Flights B and D were disturbed by '
        'failsafes and are left out of the totals.',
        '## Each flight',
        table(['flight', 'classifier', 'scenario', *columns, 'people', 'animals', 'note'],
              [[r[0], r[2], r[3], *r[5:13], r[14]] for r in rows]),
        '## Totals', table(['group', 'flights', *columns], grouped),
        '## perception_node load (headless flights)',
        table(['flight', 'max memory MiB', 'CPU (share of one core)', 'min available MiB',
               'min free swap MiB'], resources),
    ])
    with open(os.path.join(ROOT, 'flights_summary.md'), 'w') as f:
        f.write(text + '\n')
    print(text)


if __name__ == '__main__':
    main()
