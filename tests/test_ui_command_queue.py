"""界面渲染更新只提交意图，世界操作必须在后续主循环执行。"""
import sys,unittest
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
from l3_action_plugin import ChineseActionsMixin
class Station(ChineseActionsMixin):
    def __init__(self):self.executor=SimpleNamespace();self._ensure_actions()
    def _refresh_actions(self):pass
class QueueSafety(unittest.TestCase):
    def test_world_operation_deferred_beyond_render_callback(self):
        s=Station();context={'inside_update':True};calls=[]
        def play():
            self.assertFalse(context['inside_update']);calls.append('play')
        click=s._defer_ui(play);click()
        self.assertFalse(calls)
        context['inside_update']=False;s._drain_ui_requests()
        self.assertEqual(calls,['play']);s._drain_ui_requests();self.assertEqual(len(calls),1)
    def test_stop_discards_queued_start_and_does_not_restart(self):
        s=Station();calls=[]
        def start():calls.append('start')
        def stop_base():calls.append('stop')
        s._defer_ui(start)();s._defer_ui(stop_base)()
        for _ in range(10):s._drain_ui_requests()
        self.assertEqual(calls,['stop'])
    def test_repeated_click_does_not_duplicate_request(self):
        s=Station();calls=[];click=s._defer_ui(lambda:calls.append(True))
        click();click();s._drain_ui_requests();self.assertEqual(len(calls),1)
    def test_exception_is_reported_without_replaying(self):
        s=Station()
        def invalid():raise ValueError('测试拒绝')
        s._defer_ui(invalid)();s._drain_ui_requests();s._drain_ui_requests()
        self.assertIn('测试拒绝',s._status);self.assertFalse(s._ui_requests)
if __name__=='__main__':unittest.main()
