import importlib.util
from pathlib import Path
import platform
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))


@unittest.skipUnless(platform.system()=='Linux','owned process checks require Linux /proc')
class NavigationStartupTest(unittest.TestCase):
    def test_delayed_supervisor_does_not_report_failed_child_as_running(self):
        import lifecycle
        with tempfile.TemporaryDirectory(dir=ROOT/'.runtime') as directory:
            root=Path(directory);(root/'scripts').mkdir()
            source=(ROOT/'scripts/supervise.py').read_text()
            (root/'scripts/supervise.py').write_text(source.replace('def main():','def main():\n    import time; time.sleep(.35)',1))
            manager=lifecycle.Manager(root/'.runtime',root/'logs')
            with patch.object(lifecycle,'ROOT',root):
                try:
                    with self.assertRaises(RuntimeError):manager.start('startup_check',['/bin/false'])
                finally:manager.stop('startup_check')


if __name__=='__main__':unittest.main()
