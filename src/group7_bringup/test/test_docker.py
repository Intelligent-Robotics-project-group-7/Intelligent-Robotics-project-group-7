"""ZH: 离线检查容器命令与清理范围，不运行 Docker。
EN: Check container arguments and cleanup scope without running Docker.
"""
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from group7_bringup.docker_vision import build_run, stop_owned


class DockerTests(unittest.TestCase):
    def fixture(self, root):
        (root / 'src').mkdir()
        (root / 'cyclonedds_group7.xml').write_text('<CycloneDDS/>')
        for path in ('src/robot-CV/research_ws_docker/install/local_setup.bash',
                     'group7_vision_docker/perception_only.launch.py',
                     'group7_vision_docker/auto_rescue_target.py',
                     'group7_vision_docker/auto_target_policy.py',
                     'share/launch/vision_inside.launch.py'):
            target = root / path
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text('fixture')
        return NS(workspace=str(root), share=str(root / 'share'), container='group7-vision',
                  image='group7-vision-lite:jazzy', max_fps=3, threads=2)

    def test_reuses_image_network_dds_and_existing_model_mount(self):
        with tempfile.TemporaryDirectory(prefix='group7 with spaces ') as temporary:
            root = Path(temporary)
            options = self.fixture(root)
            with patch.object(os, 'getuid', return_value=1000, create=True), \
                    patch.object(os, 'getgid', return_value=1000, create=True):
                argv = build_run(options, {'ROS_DOMAIN_ID': '42'}, root / 'cid', 'token')
            self.assertEqual(argv[:2], ['docker', 'run'])
            self.assertNotIn('build', argv)
            self.assertIn('group7-vision-lite:jazzy', argv)
            self.assertIn('ROS_DOMAIN_ID=42', argv)
            self.assertIn('CYCLONEDDS_URI=file:///group7_cyclonedds.xml', argv)
            self.assertEqual(argv[argv.index('--network') + 1], 'host')
            self.assertIn('max_fps:=3', argv)
            self.assertIn('threads:=2', argv)
            self.assertTrue(any('dst=/workspace' in word for word in argv))
            self.assertTrue(any('dst=/group7_bringup/vision_inside.launch.py,readonly' in word for word in argv))

    def test_cleanup_never_stops_a_container_with_another_ownership_token(self):
        calls = []

        def runner(arguments, **kwargs):
            calls.append(arguments)
            return NS(returncode=0, stdout='someone-else\n')

        self.assertFalse(stop_owned('container-id', 'ours', runner))
        self.assertEqual(len(calls), 1)
        self.assertNotIn('stop', calls[0])

    def test_cleanup_stops_only_the_verified_container_id(self):
        calls = []

        def runner(arguments, **kwargs):
            calls.append(arguments)
            return NS(returncode=0, stdout='ours\n')

        self.assertTrue(stop_owned('verified-id', 'ours', runner))
        self.assertEqual(calls[-1], ['docker', 'stop', '-t', '20', 'verified-id'])

    def test_missing_runtime_files_fail_before_docker_run(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            options = self.fixture(root)
            (root / 'group7_vision_docker/auto_rescue_target.py').unlink()
            with self.assertRaises(ValueError):
                build_run(options, {}, root / 'cid', 'token')


if __name__ == '__main__':
    unittest.main()
