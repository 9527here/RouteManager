"""桌面自动显示工作站，无头模式不构建界面。"""
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from scripts import workcell_autostart as startup


class WorkcellAutostartTest(unittest.TestCase):
    def test_headless_does_not_install(self):
        self.assertFalse(startup.install_workcell_ui(object(), True))

    def test_gui_installs_on_existing_executor(self):
        calls = []
        module = SimpleNamespace(install=lambda executor, output: calls.append((executor, output)))
        executor = object()
        with patch.dict(sys.modules, {'workcell_plugin':module}), patch.object(startup.os, 'makedirs'):
            self.assertTrue(startup.install_workcell_ui(executor, False))
        self.assertIs(calls[0][0], executor)
        self.assertTrue(calls[0][1].endswith('outputs/unified_workcell_20261103'))

    def test_ui_failure_does_not_prevent_service_start(self):
        def broken(*args):
            raise RuntimeError('窗口不可用')
        with patch.dict(sys.modules, {'workcell_plugin':SimpleNamespace(install=broken)}), \
             patch.object(startup.os, 'makedirs'), self.assertLogs(startup.__name__, level='ERROR'):
            self.assertFalse(startup.install_workcell_ui(object(), False))


if __name__ == '__main__':
    unittest.main()
