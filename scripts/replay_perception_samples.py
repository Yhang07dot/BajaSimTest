#!/usr/bin/env python3
"""Score two algorithm versions on identical immutable sensor samples.

Scene labels reach only the scorer, never the perception function. Use a
separate snapshot directory for baseline code, containing __init__/geometry/fusion.
"""
import argparse
from collections import Counter, defaultdict
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import time

import numpy as np
from baja_perception_sim.evaluation import score_frame, summarize, score_boundary_frame, boundary_summary


def load_algorithm(directory, name):
    spec = importlib.util.spec_from_file_location(name, directory/'__init__.py',
                                                 submodule_search_locations=[str(directory)])
    package = importlib.util.module_from_spec(spec)
    sys.modules[name] = package
    spec.loader.exec_module(package)
    geometry = __import__(name+'.geometry', fromlist=['perceive'])
    fusion = __import__(name+'.fusion', fromlist=['BoundaryColour'])
    return geometry, fusion


def infer(algorithm, sample):
    geometry, fusion = algorithm
    camera = fusion.BoundaryColour(sample['rgb'], sample['k'], sample['translation'], sample['quaternion'])
    boxes, boundaries = geometry.perceive(sample['xyz'], camera)
    detections = []
    for box in boxes:
        label, score = box['_classification'] if '_classification' in box else camera.classify(box)
        detections.append({'id':'', 'class_id':label, 'score':score,
                           'position':box['centre'].tolist(), 'size':box['size'].tolist()})
    lines = [{'side':b['side'], 'confidence':.5, 'points':b['points'][:, :2].tolist()} for b in boundaries]
    return detections, lines


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, required=True)
    parser.add_argument('--scene', type=Path, required=True)
    parser.add_argument('--baseline-root', type=Path, required=True)
    parser.add_argument('--candidate-root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    manifest = json.loads((args.dataset/'manifest.json').read_text())
    cfg = json.loads(args.scene.read_text())['config']['evaluation']
    roots = {'baseline':args.baseline_root, 'candidate':args.candidate_root}
    algorithms = {v:load_algorithm(p, 'replay_'+v) for v,p in roots.items()}
    totals = {v:{'objectness':np.zeros(3,int), 'semantic':np.zeros(3,int),
                 'classes':defaultdict(Counter), 'boundary':defaultdict(float),
                 'runtime':[], 'background_fp':0} for v in roots}
    details, hashes = [], {}
    for entry in manifest['frames']:
        path = args.dataset/entry['file']
        hashes[path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
        with np.load(path, allow_pickle=False) as sample:
            meta = json.loads(str(sample['metadata']))
            frame = {'stamp':entry['stamp'], 'truth':meta['truth'], 'versions':{}}
            for version, algorithm in algorithms.items():
                start = time.perf_counter()
                pred, lines = infer(algorithm, sample)
                total = totals[version]
                total['runtime'].append(time.perf_counter()-start)
                score = score_frame(pred, meta['truth'], meta['roi'], cfg,
                                    [b['points'] for b in meta['lines']])
                for name in ('objectness','semantic'):
                    total[name] += score[name]
                total['background_fp'] += score['boundary_band_false_positives']
                for label, counts in score['classes'].items():
                    total['classes'][label].update(counts)
                boundary = score_boundary_frame(lines, meta['lines'], cfg)
                for key, value in boundary.items():
                    total['boundary'][key] += value
                frame['versions'][version] = {'predictions':pred, 'semantic':score['semantic'],
                                              'objectness':score['objectness']}
            details.append(frame)
    report = {'frames':len(details), 'first_stamp':details[0]['stamp'] if details else None,
              'last_stamp':details[-1]['stamp'] if details else None,
              'scope':'Identical sampled RGB, base_link points and calibration; not full-rate or multiple seeds',
              'dataset_sha256':hashes, 'versions':{}}
    for version,total in totals.items():
        b = total['boundary']
        report['versions'][version] = {
            **{k:summarize(*map(int,total[k])) for k in ('objectness','semantic')},
            'per_class':{k:summarize(c['tp'],c['fp'],c['fn']) for k,c in total['classes'].items()},
            'boundary':boundary_summary(b['truth_points'],b['pred_points'],b['covered'],b['correct']),
            'boundary_false_positives':total['background_fp'],
            'mean_compute_s':float(np.mean(total['runtime'])) if details else None,
            'source_sha256':{n:hashlib.sha256((roots[version]/n).read_bytes()).hexdigest()
                             for n in ('geometry.py','fusion.py','fixtures.py') if (roots[version]/n).exists()}}
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output/'comparison.json').write_text(json.dumps(report,indent=2))
    (args.output/'frames.json').write_text(json.dumps(details,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k != 'dataset_sha256'},indent=2),flush=True)
    if not details:
        raise SystemExit('No dataset frames')


if __name__ == '__main__':
    main()
