import importlib.util
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

spec = importlib.util.spec_from_file_location('wifi_test', Path(__file__).with_name('yyb_wifi.py'))
wifi = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, dbus=Mock(String=str, UInt32=int, DBusException=RuntimeError)):
    spec.loader.exec_module(wifi)


class WifiProfiles(unittest.TestCase):
    def setUp(self):
        self.profile = dict(auto=True, path='/profile')
        wifi.profiles = lambda: {'id': self.profile}
        wifi.device = '/wifi'
        wifi.props = Mock(side_effect=[{'ActiveConnection': '/active'}, {'Uuid': 'id'}])
        wifi.manager = Mock()
        wifi.run = Mock()
        wifi.run.return_value.returncode = 0
        wifi.interface = Mock()

    def call(self, action, **opts):
        return wifi.handle(dict(action=action, uuid='id', **opts))

    def test_disconnect(self):
        self.call('disconnect')
        wifi.run.assert_not_called()
        wifi.manager.DeactivateConnection.assert_called_once_with('/active')

    def test_stale(self):
        wifi.props.side_effect = [{'ActiveConnection': '/new'}, {'Uuid': 'other'}]
        self.assertRaises(wifi.Problem, self.call, 'disconnect')
        wifi.run.assert_not_called()
        wifi.manager.DeactivateConnection.assert_not_called()

    def test_failed_disconnect_keeps_settings(self):
        wifi.manager.DeactivateConnection.side_effect = RuntimeError
        self.assertRaises(wifi.Problem, self.call, 'disconnect')
        wifi.run.assert_not_called()

    def test_failures_are_per_profile(self):
        a, b = 'a'*36, 'b'*36
        begin = "device (wlan0): Activation: starting connection 'private' (%s)"
        failed = "device (wlan0): state change: config -> failed (reason 'no-secrets')"
        log = [begin % a, failed, begin % b, failed,
               begin % a, 'device (wlan0): state change: secondaries -> activated']
        wifi.run.return_value.stdout = '\n'.join(log).encode()
        result = wifi.recent_failures()
        self.assertEqual(set(result), {b})
        self.assertIn('密码',result[b])
        self.assertNotIn('private', str(result))
        wifi.run.side_effect = OSError
        self.assertEqual(wifi.recent_failures(), {})

    def test_wait_for_network_manager(self):
        spec = importlib.util.spec_from_file_location('setup_test',Path(__file__).with_name('setup_ap.py'))
        ap = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, dbus=Mock()):
            spec.loader.exec_module(ap)
        for state in (20,30,40,50,60,70,80,90,100,110,120):
            ap.command = Mock(return_value=('%d (state)' % state).encode())
            self.assertEqual(ap.ready_to_start(), state in (30,120))

    def test_explicit_auto(self):
        self.call('auto', enabled=False)
        wifi.run.assert_called_once_with('nmcli','con','modify','uuid','id','connection.autoconnect','no')
        wifi.manager.DeactivateConnection.assert_not_called()

    def test_manual_priority(self):
        self.call('auto', enabled=False)
        self.call('priority', priority=0)
        self.assertNotIn('connection.autoconnect', wifi.run.call_args[0])
        self.assertRaises(wifi.Problem, self.call, 'auto', enabled='false')

    def test_update(self):
        profile = wifi.interface.return_value
        profile.GetSettings.return_value = {wifi.SEC: {'key-mgmt':'wpa-psk'}, 'connection':{'autoconnect':False}}
        self.assertRaises(wifi.Problem, self.call, 'password', password='short')
        profile.Update.assert_not_called()
        result = self.call('password', password='sample-only')
        config = profile.Update.call_args[0][0]
        self.assertEqual(config[wifi.SEC]['psk'], 'sample-only')
        self.assertFalse(config['connection']['autoconnect'])
        self.assertNotIn('sample-only', str(result))
        wifi.run.assert_not_called()
        wifi.manager.ActivateConnection.assert_not_called()

    def test_non_psk(self):
        wifi.interface.return_value.GetSettings.return_value = {}
        self.assertRaises(wifi.Problem, self.call, 'password', password='sample-only')
        wifi.interface.return_value.Update.assert_not_called()
