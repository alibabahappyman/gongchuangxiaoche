import tempfile
import unittest
from unittest.mock import Mock
from vision_probe import Worker, Probe, validate, COMMANDS


class ProbeTest(unittest.TestCase):
    def worker(self, task):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        w = Worker(tmp.name+'/state',task)
        w.uart = Mock()
        w.uart.read.return_value = task[0].encode()
        w.uart.write.return_value = 11
        return w

    def test_gate(self):
        for task in COMMANDS:
            code = validate(dict(stationary=True,task=task,code='123+231+312+123'))[1]
            self.assertEqual(bool(code),task in '234abcmno')
        for opts in [dict(task='x'),dict(task='r',stationary=True),dict(task='m',stationary=True)]:
            with self.assertRaises(ValueError):
                validate(opts)

    def test_real_frame_required(self):
        w = self.worker('7fine')
        self.assertIsNone(w.receive(1,None,1,None))
        w.uart.read.assert_not_called()
        self.assertEqual(w.receive(None,1,None,None),'7')
        self.assertEqual(w.state['events'],[dict(rx='37')])

    def test_targets(self):
        parsed = dict(batch1=dict(colors='rgb'),batch2=dict(colors='bgr'))
        for task,color in zip('234abcmno','rgbbgrbgr'):
            w = self.worker(task)
            w.receive(None,1,None,parsed)
            self.assertEqual(w.state['color'],color)

    def test_qr(self):
        w = self.worker('1')
        for i,part in enumerate((b'123231000',b'312123000')):
            self.assertEqual(w.receive(1,None,None,None),'1')
            pkt = b'\xff'+part+b'\xfe'
            w.write(pkt)
            self.assertEqual(w.state['events'][i]['tx'],pkt.hex())
            self.assertEqual(w.finished,i==1)

    def test_failure(self):
        w = self.worker('1')
        w.receive(1,None,None,None)
        w.write(b'\xff000000000\xfe')
        self.assertTrue(w.finished)
        w = self.worker('k')
        w.receive(None,None,1,None)
        w.uart.write.return_value = 3
        with self.assertRaises(SystemExit):
            w.write(b'\xff900000000\xfe')
        self.assertNotIn('tx',w.state['events'][0])

    def test_wrong_command(self):
        w = self.worker('x')
        w.uart.read.return_value = b'7'
        with self.assertRaises(ValueError):
            w.receive(None,1,None,None)
        w.uart.write.assert_not_called()

    def test_other_client(self):
        p = Probe()
        p.proc,p.actor,p.token = Mock(),('admin','a'),'abc'
        with self.assertRaises(ValueError):
            p.request(dict(op='poll',token='abc'),('admin','b'),None)
