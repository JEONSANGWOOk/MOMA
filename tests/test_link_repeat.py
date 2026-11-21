import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import threading
from concurrent.futures import Future
from seer_control.link_repeat import LinkRepeat


def fixture(real=False):
    a=NS(real=real,connected=True,generation=1,current_robot_map='map',sim=NS(route=[]),after=Mock(),log=Mock(),last_state=0)
    a.current_state=Mock(return_value={'last_node':'LM2','speed':0})
    a._departure_link=NS(thread=NS(is_alive=lambda:False),stop=threading.Event(),success=True)
    r=LinkRepeat(a);r.active=True;r.total=2;r.current=1;r.link=a._departure_link;r.context=r.snapshot();r.started=0;r.arrived_since=None;r.check=None;r.next_due=None
    return a,r


class RepeatTests(unittest.TestCase):
    def test_real_start_localizes_before_first_navigation(self):
        a,r=fixture(True);r.active=False;r.prepare=Mock();r.next_cycle=Mock()
        r.start(2);r.prepare.assert_called_once_with('start');r.next_cycle.assert_not_called()
    def test_real_return_localizes_including_last_cycle(self):
        for current in (1,2):
            a,r=fixture(True);a.last_state=2;r.current=current;r.prepare=Mock();r.next_cycle=Mock()
            a.raw={'all':{'current_station':'LM2','target_id':'LM2','task_status':4}}
            f=Future();f.set_result(True)
            with patch('seer_control.link_repeat.time.monotonic',return_value=2),patch('seer_control.link_repeat.runtime_check',return_value=f):r.tick()
            r.prepare.assert_called_once_with('return');r.next_cycle.assert_not_called()
    def test_successful_localization_starts_next_without_two_second_delay(self):
        import queue
        a,r=fixture(True);r.prepare_reason='return';r.localization_messages=queue.Queue();r.localization=Future();r.localization.set_result({'confidence':.93});r.next_cycle=Mock()
        r.localization_tick();r.next_cycle.assert_called_once()
    def test_final_return_completes_only_after_localization(self):
        import queue
        a,r=fixture(True);r.current=2;r.prepare_reason='return';r.localization_messages=queue.Queue();r.localization=Future();r.next_cycle=Mock()
        r.localization_tick();self.assertTrue(r.active)
        r.localization.set_result({'confidence':.92});r.localization_tick()
        self.assertFalse(r.active);r.next_cycle.assert_not_called();self.assertIn('정합 완료',r.message)
    def test_failed_or_cancelled_localization_never_starts(self):
        import queue
        for cancel in (True,False):
            a,r=fixture(True);r.prepare_reason='start';r.localization_messages=queue.Queue();r.localization=Future();r.localization.set_exception(ValueError('alignment failed'));r.next_cycle=Mock()
            if cancel:r.cancel()
            r.localization_tick();self.assertFalse(r.active);r.next_cycle.assert_not_called()
    def test_real_runtime_failure_blocks_localization(self):
        a,r=fixture(True);a.last_state=2;r.prepare=Mock();a.raw={'all':{'current_station':'LM2','target_id':'LM2','task_status':4}}
        f=Future();f.set_exception(ValueError('native error'))
        with patch('seer_control.link_repeat.time.monotonic',return_value=2),patch('seer_control.link_repeat.runtime_check',return_value=f):r.tick()
        self.assertFalse(r.active);r.prepare.assert_not_called()
    def test_selected_three_sim_cycles_finish_exactly_three_times(self):
        a,r=fixture();r.active=False
        def launch(app,autostart):app._departure_link=NS(thread=NS(is_alive=lambda:False),stop=threading.Event(),success=True)
        with patch('seer_control.departure_link.show_departure_link',side_effect=launch) as start:
            r.start(3)
            for i in range(3):r.tick()
            self.assertFalse(r.active);self.assertEqual(start.call_count,3)
    def test_context_or_cancel_blocks_next_cycle(self):
        for cancel in (True,False):
            a,r=fixture();r.next_cycle=Mock()
            if cancel:r.link.stop.set()
            else:a.current_robot_map='changed'
            r.tick();self.assertFalse(r.active);r.next_cycle.assert_not_called()


class RuntimeCompletionTests(unittest.TestCase):
    def test_normal_servo_off_after_end_tracking_is_complete(self):
        from seer_control.link_repeat import runtime_finished
        self.assertTrue(runtime_finished({'servo':{'state':[2,2],'tracking':[False,False],'error':[0,0],'idling':[False,False]}}))
    def test_powered_idle_and_mixed_off_idle_are_complete(self):
        from seer_control.link_repeat import runtime_finished
        for state,idle in [([0,0],[True,True]),([0,2],[True,False])]:
            self.assertTrue(runtime_finished({'servo':{'state':state,'tracking':[False,False],'error':[0,0],'idling':idle}}))
    def test_busy_paused_or_still_tracking_never_complete(self):
        from seer_control.link_repeat import runtime_finished
        for state,tracking,idle in [([0,0],[True,True],[False,False]),([2,2],[True,False],[False,False]),([1,2],[False,False],[False,False])]:
            self.assertFalse(runtime_finished({'servo':{'state':state,'tracking':tracking,'error':[0,0],'idling':idle}}))
    def test_emergency_native_error_and_missing_fields_block(self):
        from seer_control.link_repeat import runtime_finished
        for servo in [{'state':[6,6],'tracking':[False,False],'error':[0,0],'idling':[False,False]}, {'state':[2,2],'tracking':[False,False],'error':[7,0],'idling':[False,False]}, {'error':[0,0]}]:
            with self.assertRaises(ValueError):runtime_finished({'servo':servo})
