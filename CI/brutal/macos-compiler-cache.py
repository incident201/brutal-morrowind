#!/usr/bin/env python3
"""Restore a compiler checkpoint outside the shared Actions cache quota; report real hits."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import time
from urllib.parse import urlencode


def api(path):
    return json.loads(subprocess.check_output(['gh', 'api', path], text=True))


def trusted_checkpoint(run, repository, default_branch):
    branch = run.get('head_branch') or ''
    return ((run.get('head_repository') or {}).get('full_name') == repository
            and ((branch == default_branch
                  and run['event'] in ('push', 'workflow_dispatch'))
                 or (run['event'] == 'push' and run['path'] == '.github/workflows/release.yml'
                     and branch.startswith('v'))))


def restore(artifact, directory):
    repository = os.environ['GITHUB_REPOSITORY']
    repo = api(f'repos/{repository}')
    query = urlencode({'name': artifact, 'per_page': 100})
    checkpoints = api(f'repos/{repository}/actions/artifacts?{query}')['artifacts']
    for checkpoint in checkpoints:
        if checkpoint['name'] != artifact or checkpoint['expired']:
            continue
        run = api(f'repos/{repository}/actions/runs/{checkpoint["workflow_run"]["id"]}')
        # A PR artifact must never become a default-branch compiler cache.
        if not trusted_checkpoint(run, repository, repo['default_branch']):
            continue
        directory.mkdir(parents=True, exist_ok=True)
        result = subprocess.run(['gh', 'run', 'download', str(run['id']), '--repo', repository,
                                 '--name', artifact, '--dir', str(directory)])
        if result.returncode:
            raise RuntimeError('Compiler checkpoint download failed')
        print(f'Restored compiler checkpoint {artifact} from run {run["id"]}')
        Path(os.environ['RUNNER_TEMP'], 'compiler-checkpoint.json').write_text(
            json.dumps({'artifact': artifact, 'run_id': run['id']}))
        return
    print('No trusted compiler checkpoint found; this is a cold compiler cache.')


def report(output, restored_key):
    stats = json.loads(subprocess.check_output(['ccache', '--print-stats', '--format=json'], text=True))
    hits = stats.get('direct_cache_hit', 0) + stats.get('preprocessed_cache_hit', 0)
    misses = stats.get('cache_miss', 0)
    calls = hits + misses
    hit_rate = 100 * hits / calls if calls else None
    start = Path(os.environ['RUNNER_TEMP'], 'compiler-build-start')
    checkpoint = Path(os.environ['RUNNER_TEMP'], 'compiler-checkpoint.json')
    result = {'restored_actions_key': restored_key or None,
              'checkpoint': json.loads(checkpoint.read_text()) if checkpoint.exists() else None,
              'hits': hits, 'misses': misses, 'hit_rate_percent': hit_rate,
              'build_seconds': time.time() - float(start.read_text()) if start.exists() else None,
              'raw_statistics': stats}
    output.write_text(json.dumps(result, indent=2) + '\n')
    ratio = f'{hit_rate:.1f}%' if hit_rate is not None else 'no cacheable compiler calls'
    text = f'Compiler cache: {hits} hits, {misses} misses; hit rate {ratio}'
    print(text)
    subprocess.run(['ccache', '-s'], check=True)
    if summary := os.environ.get('GITHUB_STEP_SUMMARY'):
        with open(summary, 'a') as stream:
            stream.write('## Compiler cache\n\n' + text + '\n\n')
            stream.write(f'Actions archive: `{restored_key or "miss"}`.\n\n')
            stream.write(f'Build stage: {result["build_seconds"]:.1f} seconds.\n' if start.exists() else '')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    restore_parser = sub.add_parser('restore')
    restore_parser.add_argument('--artifact', required=True)
    restore_parser.add_argument('--directory', type=Path, required=True)
    report_parser = sub.add_parser('report')
    report_parser.add_argument('--output', type=Path, required=True)
    report_parser.add_argument('--restored-key', default='')
    sub.add_parser('start')
    args = parser.parse_args()
    if args.command == 'restore':
        restore(args.artifact, args.directory)
    elif args.command == 'report':
        report(args.output, args.restored_key)
    else:
        subprocess.run(['ccache', '-z'], check=True)
        Path(os.environ['RUNNER_TEMP'], 'compiler-build-start').write_text(str(time.time()))


if __name__ == '__main__':
    main()
