import io
import json
import unittest
from unittest.mock import Mock
from seer_control.runtime_tracking import set_tracking


def status(flags=(False,False),idle=(False,False),state=(2,2)):
    return {'servo':{'tracking':list(flags),'state':list(state),'idling':list(idle),'error':[0,0]}}

def response(data):return io.BytesIO(json.dumps(data).encode())

class TrackingTests(unittest.TestCase):
    def test_explicit_on_sends_one_viewer_toggle_and_verifies(self):
        op=Mock();op.open.side_effect=[response({'connected':True}),response(status()),response({'status':'success'}),response({'connected':True}),response(status((True,False),(True,False),(0,2)))]
        result=set_tracking('http://localhost:8000/runtime.html','robot',True,Mock(),op)
        posts=[c.args[0] for c in op.open.call_args_list if not isinstance(c.args[0],str)]
        self.assertEqual(len(posts),1);self.assertEqual(json.loads(posts[0].data),{'type':'robot'})
        self.assertTrue(result['servo']['tracking'][0])
    def test_already_requested_state_never_toggles(self):
        op=Mock();op.open.side_effect=[response({'connected':True}),response(status())]
        set_tracking('http://localhost:8000','amr',False,Mock(),op)
        self.assertEqual(op.open.call_count,2)
    def test_timeout_never_resends_toggle(self):
        op=Mock();op.open.side_effect=[response({'connected':True}),response(status()),TimeoutError('lost response')]
        with self.assertRaises(TimeoutError):set_tracking('http://localhost:8000','amr',True,Mock(),op)
        self.assertEqual(op.open.call_count,3)
    def test_busy_or_guard_failure_never_toggles(self):
        op=Mock();op.open.side_effect=[response({'connected':True}),response(status((True,True),(False,False),(0,0)))]
        with self.assertRaises(ValueError):set_tracking('http://localhost:8000','robot',False,Mock(),op)
        self.assertEqual(op.open.call_count,2)
        op=Mock()
        with self.assertRaises(ValueError):set_tracking('http://localhost:8000','robot',True,Mock(side_effect=ValueError('moving')),op)
        op.open.assert_not_called()
