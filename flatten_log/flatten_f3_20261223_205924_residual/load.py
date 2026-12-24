"""1차 실기 기록(읽기 전용)에서 전 측정, 쓸기, 후 측정을 묶는다. 높이는 모두 같은 날끝 기준 Z (mm)."""
import json, os, re, glob
import numpy as np
R = '/home/yg-gulbi/ws_cobot_pjt/C_1_project/ws_cobot_pjt/logs/flatten/'
TRIPLES = [('20261213_113131', '20261213_113431', '20261213_113721'), ('20261213_114643', '20261213_114947', '20261213_115339'), ('20261213_122531', '20261213_123043', '20261213_123451'),
           ('20261213_125802', '20261213_130630', '20261213_131049'), ('20261213_172456', '20261213_173150', '20261213_173514'),
           ('20261214_194440', '20261214_194937', '20261214_195310'), ('20261214_200037', '20261214_200845', '20261214_201231'), ('20261214_201949', '20261214_202834', '20261214_203053'),
           ('20261214_203425', '20261214_204238', '20261214_204613'), ('20261214_205011', '20261214_205925', '20261214_210255')]
def scan(run):
    p = json.load(open(R + run + '_s04_surf/summary.json'))['points']
    return {round(q['x']): (q['z_contact'], q['stop_reason']) for q in p}
def strokes(run):
    d = R + run + '_s04_drag/'; j = json.load(open(d + 'run.json')); c = j['config']; out = []
    ev = open(d + 'events.log').read(); done = len(re.findall(r'\[drag\] \d+/\d+', ev))
    for l in c['labels'][:done]:
        m = re.match(r'.*?_?(\d+)to(\d+)_z([\d.]+)', l); out.append((float(m[1]), float(m[2]), float(m[3])) if m else l)
    return out, len(c['labels']), j.get('command', '')
