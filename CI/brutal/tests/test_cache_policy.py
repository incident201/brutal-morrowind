import importlib.util
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location('policy', Path(__file__).parents[1] / 'prune-actions-caches.py')
policy = importlib.util.module_from_spec(spec)
spec.loader.exec_module(policy)
spec = importlib.util.spec_from_file_location('checkpoint', Path(__file__).parents[1] / 'macos-compiler-cache.py')
checkpoint = importlib.util.module_from_spec(spec)
spec.loader.exec_module(checkpoint)


def cache(i, platform='linux', ref='refs/heads/main', size=100):
    return {'id': i, 'key': f'ccache-{platform}-{i:040x}', 'ref': ref,
            'created_at': f'2026-12-10T00:00:{i:02}Z', 'last_accessed_at': f'2026-12-10T00:00:{i:02}Z',
            'size_in_bytes': size}


class CachePolicyTest(unittest.TestCase):
    def deleted(self, entries, budget=10000, closed=()):
        plan, _ = policy.deletion_plan(entries, 'refs/heads/main', set(closed), budget)
        return {entry['id'] for entry, _ in plan}

    def test_retains_two_main_generations_per_platform(self):
        self.assertEqual(self.deleted([cache(1), cache(2), cache(3), cache(4, 'macos-cross-arm64')]), {1})

    def test_closed_pr_caches_are_removed_but_open_pr_keeps_latest(self):
        entries = [cache(1, ref='refs/pull/119/merge'), cache(2, ref='refs/pull/120/merge')]
        self.assertEqual(self.deleted(entries, closed=(119,)), {1})

    def test_duplicate_tag_cache_uses_available_main_copy(self):
        main, tag = cache(1), cache(2, ref='refs/tags/v0.5.0-rc2')
        tag['key'] = main['key']
        self.assertEqual(self.deleted([main, tag]), {2})

    def test_budget_never_removes_last_main_cache_of_any_platform(self):
        entries = [cache(1), cache(2), cache(3, 'macos-cross-arm64'), cache(4, 'windows-2022')]
        self.assertEqual(self.deleted(entries, budget=1), {1})

    def test_dependency_and_build_image_caches_are_never_deleted(self):
        dependency = cache(1)
        dependency['key'] = 'python-runtime-linux-abcdef'
        self.assertEqual(self.deleted([dependency, cache(2)], budget=1), set())

    def test_other_branches_keep_only_latest_generation(self):
        self.assertEqual(self.deleted([cache(1, ref='refs/heads/work'), cache(2, ref='refs/heads/work')]), {1})

    def test_artifact_from_pull_request_is_never_promoted_to_main(self):
        run = {'head_repository': {'full_name': 'owner/repo'}, 'head_branch': 'main',
               'event': 'pull_request', 'path': '.github/workflows/macos-cross.yml'}
        self.assertFalse(checkpoint.trusted_checkpoint(run, 'owner/repo', 'main'))

    def test_manual_default_branch_checkpoint_is_trusted(self):
        run = {'head_repository': {'full_name': 'owner/repo'}, 'head_branch': 'main',
               'event': 'workflow_dispatch', 'path': '.github/workflows/macos-cross.yml'}
        self.assertTrue(checkpoint.trusted_checkpoint(run, 'owner/repo', 'main'))
        run['head_repository'] = {'full_name': 'fork/repo'}
        self.assertFalse(checkpoint.trusted_checkpoint(run, 'owner/repo', 'main'))

    def test_only_release_workflow_can_supply_a_tag_checkpoint(self):
        run = {'head_repository': {'full_name': 'owner/repo'}, 'head_branch': 'v0.5.0-rc2',
               'event': 'push', 'path': '.github/workflows/release.yml'}
        self.assertTrue(checkpoint.trusted_checkpoint(run, 'owner/repo', 'main'))
        run['path'] = '.github/workflows/unrelated.yml'
        self.assertFalse(checkpoint.trusted_checkpoint(run, 'owner/repo', 'main'))

    def test_checkpoints_keep_two_per_platform_and_ignore_untrusted(self):
        artifacts = [{'id': i, 'name': 'compiler-cache-macos-cross-arm64', 'created_at': str(i)}
                     for i in range(1, 5)]
        artifacts.append({'id': 5, 'name': 'compiler-cache-macos-arm64', 'created_at': '5'})
        deleted = policy.checkpoint_deletion_plan(artifacts, {1, 2, 3, 5})
        self.assertEqual({a['id'] for a in deleted}, {1})


if __name__ == '__main__':
    unittest.main()
