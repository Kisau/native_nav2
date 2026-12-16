"""Make the repository's offline pytest suite visible to colcon test."""
import subprocess
import sys
import unittest
from pathlib import Path


class SoftwareSuite(unittest.TestCase):
    def test_offline_pytest(self):
        root = Path(__file__).resolve().parents[3]
        result = subprocess.run([sys.executable, '-m', 'pytest', '-q',
                                 str(root / 'tests'),
                                 '--junitxml=' + str(root / 'build' /
                                                     'u_corridor_nav2' /
                                                     'offline_pytest.xml')], cwd=str(root),
                                check=False)
        self.assertEqual(result.returncode, 0)
