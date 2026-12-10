#!/usr/bin/env python3
"""Keep useful compiler caches without evicting other platforms from Actions storage."""
import argparse
from collections import defaultdict
import importlib.util
import json
import os
from pathlib import Path
import re
import subprocess


def compiler_group(key):
    match = re.fullmatch(r'(ccache-(?:linux|windows-.+|macos-.+))-[0-9a-f]{40}', key)
    return match.group(1) if match else None


def deletion_plan(caches, default_ref, closed_prs, budget):
    """Preserve the newest main cache for every compiler/platform, even over budget."""
    groups = defaultdict(list)
    for cache in caches:
        group = compiler_group(cache['key'])
        if group:
            groups[group, cache['ref']].append(cache)
    deleted, protected = {}, set()
    main_keys = {c['key'] for c in caches if c['ref'] == default_ref}
    for (group, ref), entries in groups.items():
        entries.sort(key=lambda c: (c['created_at'], c['id']), reverse=True)
        pr = re.fullmatch(r'refs/pull/(\d+)/(?:merge|head)', ref)
        for index, cache in enumerate(entries):
            reason = None
            if pr and int(pr[1]) in closed_prs:
                reason = 'closed pull request'
            elif ref != default_ref and cache['key'] in main_keys:
                reason = 'same compiler/source cache is available on main'
            elif index >= (2 if ref == default_ref else 1):
                reason = 'superseded compiler cache'
            if reason:
                deleted[cache['id']] = (cache, reason)
            elif ref == default_ref and index == 0:
                protected.add(cache['id'])
    remaining = sum(c['size_in_bytes'] for c in caches if c['id'] not in deleted)
    candidates = sorted((c for c in caches if compiler_group(c['key'])
                         and c['id'] not in deleted and c['id'] not in protected),
                        key=lambda c: (c['last_accessed_at'], c['created_at'], c['id']))
    for cache in candidates:
        if remaining <= budget:
            break
        deleted[cache['id']] = (cache, 'reserve space for in-flight builds')
        remaining -= cache['size_in_bytes']
    return list(deleted.values()), remaining


def checkpoint_deletion_plan(artifacts, trusted_ids):
    groups = defaultdict(list)
    for artifact in artifacts:
        if artifact['id'] in trusted_ids:
            groups[artifact['name']].append(artifact)
    deleted = []
    for entries in groups.values():
        entries.sort(key=lambda a: (a['created_at'], a['id']), reverse=True)
        deleted.extend(entries[2:])
    return deleted


def api(path, method='GET'):
    result = subprocess.run(['gh', 'api', '--method', method, path],
                            capture_output=True, text=True)
    if result.returncode:
        if method == 'DELETE' and '404' in result.stderr:
            return None  # Another completed build already pruned it.
        raise RuntimeError(result.stderr.strip())
    return json.loads(result.stdout) if result.stdout else None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply', action='store_true')
    parser.add_argument('--budget-gib', type=float, default=8)
    args = parser.parse_args()
    repository = os.environ['GITHUB_REPOSITORY']
    default_branch = api(f'repos/{repository}')['default_branch']
    caches = []
    for page in range(1, 101):
        batch = api(f'repos/{repository}/actions/caches?per_page=100&page={page}')['actions_caches']
        caches.extend(batch)
        if len(batch) < 100:
            break
    closed = set()
    numbers = {int(m[1]) for c in caches
               if (m := re.fullmatch(r'refs/pull/(\d+)/(?:merge|head)', c['ref']))}
    for number in numbers:
        if api(f'repos/{repository}/pulls/{number}')['state'] == 'closed':
            closed.add(number)
    plan, remaining = deletion_plan(caches, f'refs/heads/{default_branch}', closed,
                                    int(args.budget_gib * 1024**3))
    for cache, reason in plan:
        print(('Delete' if args.apply else 'Would delete'), cache['id'], cache['key'], cache['ref'], reason)
        if args.apply:
            api(f'repos/{repository}/actions/caches/{cache["id"]}', 'DELETE')
    print(f'{len(plan)} compiler caches selected; {remaining} bytes retained across all cache types')
    print('Newest main compiler caches and all Python/Qt/build-image caches are protected.')
    spec = importlib.util.spec_from_file_location('checkpoint', Path(__file__).with_name('macos-compiler-cache.py'))
    checkpoint_policy = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(checkpoint_policy)
    artifacts, trusted = [], set()
    for name in ('compiler-cache-macos-cross-arm64', 'compiler-cache-macos-arm64'):
        for page in range(1, 101):
            batch = api(f'repos/{repository}/actions/artifacts?name={name}&per_page=100&page={page}')['artifacts']
            for artifact in batch:
                if artifact['name'] != name or artifact['expired']:
                    continue
                run = api(f'repos/{repository}/actions/runs/{artifact["workflow_run"]["id"]}')
                if checkpoint_policy.trusted_checkpoint(run, repository, default_branch):
                    artifacts.append(artifact)
                    trusted.add(artifact['id'])
            if len(batch) < 100:
                break
    for artifact in checkpoint_deletion_plan(artifacts, trusted):
        print(('Delete' if args.apply else 'Would delete'), 'superseded compiler checkpoint',
              artifact['id'], artifact['name'])
        if args.apply:
            api(f'repos/{repository}/actions/artifacts/{artifact["id"]}', 'DELETE')
    print('The newest two trusted compiler checkpoints per platform are retained; package artifacts are untouched.')


if __name__ == '__main__':
    main()
