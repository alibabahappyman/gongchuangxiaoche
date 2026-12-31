import sys
import unittest
import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import importlib.util

spec = importlib.util.spec_from_file_location('mode_test',Path(__file__).with_name('yyb_wifi.py'))
m = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules,{'dbus':SimpleNamespace()}):
    spec.loader.exec_module(m)


class Modes(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        self.calls = []
        self.match = False
        self.ok = True
        self.other = False
        def run(*args):
            self.calls.append(args)
            if args[-1]==m.MATCH:
                if 'start' in args:
                    self.assertFalse(m.READY.exists())
                    self.match = True
                if 'stop' in args:
                    self.match = False
            return SimpleNamespace(returncode=0)
        patches = [
            patch.multiple(m,MODE=root/'mode',READY=root/'ready',SERIAL=root/'serial',
                           listening=lambda port:self.match and self.ok,
                           vision_processes=lambda:dict(vision=self.other),run=run),
            patch.object(m.time,'sleep'),patch.object(m.os,'fchmod',create=True),
            patch.object(m.os,'fsync')]
        for item in patches:
            item.start()
            self.addCleanup(item.stop)
        m.SERIAL.mkdir()
        (m.SERIAL/'stm').touch()
        m.MODE.write_text('debug')
        m.READY.touch()

    def test_cycle(self):
        m.transition('match')
        self.assertTrue(self.match)
        self.assertEqual(m.boot_mode(),'match')
        self.assertIn(('systemctl','--no-block','start',m.TUNNEL),self.calls)
        self.match = False
        self.calls.clear()
        m.restore_at_boot()
        self.assertTrue(self.match)
        self.assertIn(('systemctl','--no-block','start',m.TUNNEL),self.calls)
        m.transition('debug')
        self.assertFalse(self.match)
        self.assertEqual(m.boot_mode(),'debug')
        m.READY.unlink()
        m.restore_at_boot()
        self.assertTrue(m.READY.exists())
        self.assertIn(m.TUNNEL,self.calls[-1])

    def test_no_serial(self):
        (m.SERIAL/'stm').unlink()
        with self.assertRaises(m.Problem):
            m.transition('match')
        self.assertTrue(m.READY.exists())
        self.assertEqual(self.calls,[])

    def test_timeout(self):
        self.ok = False
        with self.assertRaises(m.Problem):
            m.transition('match')
        self.assertTrue(m.READY.exists())
        self.assertFalse(self.match)
        self.assertEqual(m.boot_mode(),'debug')

    def test_old_process(self):
        m.READY.unlink()
        self.other = True
        for target in ('debug','match'):
            with self.assertRaises(m.Problem):
                m.transition(target)
        self.assertFalse(m.READY.exists())

    def test_corruption(self):
        m.READY.unlink()
        m.MODE.write_text('broken')
        with self.assertRaises(m.Problem):
            m.restore_at_boot()
        self.assertEqual(self.calls,[])

    def test_failed_write(self):
        with patch.object(m.os,'replace',side_effect=OSError), self.assertRaises(m.Problem):
            m.transition('match')
        self.assertFalse(self.match)
        self.assertEqual(m.boot_mode(),'debug')

    def test_stationary_required(self):
        with self.assertRaises(m.Problem):
            m.switch_mode(dict(target='match'))


    def test_camera_stuck(self):
        import ast
        from unittest.mock import MagicMock
        source = Path(__file__).resolve().parent.parent/'nano_cameras.py'
        tree = ast.parse(source.read_text(encoding='utf-8-sig'))
        tree.body = [n for n in tree.body if getattr(n,'name',None)=='switch_vision']
        cam = MagicMock()
        cam.cv.wait_for.return_value = False
        proc = MagicMock()
        ctx = dict(managed=True,cams={'down':cam},time=m.time,subprocess=proc,json=m.json)
        exec(compile(tree,str(source),'exec'),ctx)
        with self.assertRaisesRegex(ValueError,'相机尚未释放'):
            ctx['switch_vision'](dict(target='match',stationary=True))
        cam.configure.assert_called_once_with('close',None)
        proc.run.assert_not_called()


if __name__=='__main__':
    unittest.main()
