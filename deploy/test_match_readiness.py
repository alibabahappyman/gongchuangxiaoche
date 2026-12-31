import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.extend([str(ROOT), str(ROOT/'nano_web_vision')])
from match_readiness import evidence, current_log, config_status

OPEN = '串口已打开: /dev/ttyUSB0\n'
FRAME = "'987654321' -> ff 39 38 37 36 35 34 33 32 31 fe\n"
SENT = OPEN + '[串口发] ' + FRAME


class Readiness(unittest.TestCase):
    def test_handshake(self):
        self.assertFalse(evidence(OPEN+'[握手] 已发送就绪信号 987654321')[1])
        self.assertEqual(evidence(SENT)[:3], ('ok', True, ''))
        self.assertEqual(evidence(SENT+'>>> 激活任务: k (test)')[2], 'k')

    def test_lost(self):
        for msg in ['收发异常', '发送失败', '掉线,', '补发失败']:
            log = SENT+'[串口] '+msg+'\n'
            self.assertEqual(evidence(log)[:2], ('lost', False))
            self.assertEqual(evidence(log+'掉线重连成功\n[串口] 重连补发: '+FRAME)[:2], ('ok', True))
        self.assertEqual(evidence(SENT+'回退到键盘模式')[:2], ('keyboard', False))

    def test_session(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)/'log'
            p.write_text(' start_vision ====vision_main started pid=11\n'+SENT+
                         ' start_vision ====vision_main started pid=114\n', encoding='utf8')
            self.assertFalse(current_log('11', p))
            self.assertFalse(evidence(current_log('114', p))[1])

    def test_config(self):
        with tempfile.TemporaryDirectory() as d:
            folder = Path(d)
            self.assertTrue(config_status(folder)[0])
            for name in ['material_color_thresholds', 'ring7', 'align', 'material_circles']:
                p = folder/(name+'.json')
                p.write_text('{')
                self.assertFalse(config_status(folder)[0])
                p.unlink()
