#!/usr/bin/env python3
"""Generate a candidate Nav2 config from measured base_link extents, never apply it."""
import argparse
import math
from pathlib import Path

import yaml


def generate(source, destination, extents):
    source, destination = Path(source), Path(destination)
    if source.resolve() == destination.resolve():
        raise ValueError('Input and output must differ')
    if destination.exists():
        raise ValueError('Output exists; choose a new filename')
    if not all(math.isfinite(value) and value > 0 for value in extents.values()):
        raise ValueError('All measured extents must be finite, positive metres')
    data = yaml.safe_load(source.read_text())
    try:
        costmaps = [data[name][name]['ros__parameters']
                    for name in ('global_costmap', 'local_costmap')]
    except (KeyError, TypeError) as exc:
        raise ValueError('Input must contain both Nav2 costmaps') from exc
    front, rear, left, right = (extents[key] for key in
                                ('front', 'rear', 'left', 'right'))
    footprint = str([[front, left], [front, -right],
                     [-rear, -right], [-rear, left]])
    for params in costmaps:
        params.pop('robot_radius', None)
        params['footprint'] = footprint
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open('x') as stream:
        yaml.safe_dump(data, stream, sort_keys=False)
    return destination


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--params', required=True)
    parser.add_argument('--output', required=True)
    for side in ('front', 'rear', 'left', 'right'):
        parser.add_argument('--' + side, type=float, required=True)
    args = parser.parse_args()
    try:
        output = generate(args.params, args.output,
                          {side: getattr(args, side) for side in
                           ('front', 'rear', 'left', 'right')})
    except (OSError, ValueError, yaml.YAMLError) as exc:
        parser.error(str(exc))
    print('Generated candidate only; not applied:', output)


if __name__ == '__main__':
    main()
