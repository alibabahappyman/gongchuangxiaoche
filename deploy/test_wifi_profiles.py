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
        wifi.run.assert_called_once_with('nmcli','con','modify','uuid','id','connection.autoconnect','no')
        wifi.manager.DeactivateConnection.assert_called_once_with('/active')

    def test_stale(self):
        wifi.props.side_effect = [{'ActiveConnection': '/new'}, {'Uuid': 'other'}]
        self.assertRaises(wifi.Problem, self.call, 'disconnect')
        wifi.run.assert_not_called()
        wifi.manager.DeactivateConnection.assert_not_called()

    def test_restore(self):
        wifi.manager.DeactivateConnection.side_effect = RuntimeError
        self.assertRaises(wifi.Problem, self.call, 'disconnect')
        self.assertEqual([x[0][-1] for x in wifi.run.call_args_list], ['no','yes'])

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
