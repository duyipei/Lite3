"""No hardware endpoints: deadman, freshness and keyboard safety contracts."""
import os
import time
import unittest
from unittest.mock import Mock
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from PyQt5.QtCore import Qt,QEvent
from PyQt5.QtGui import QKeyEvent
from PyQt5.QtWidgets import QApplication,QWidget,QVBoxLayout,QLineEdit
from ui.backend.console_manual import ManualLease,ManualSupervisor,ManualWorker,velocity
from ui.core import ConsoleSession
from ui.manual import ManualPanel
from ui.backend.console_runtime import factory_child_environment


class ManualControlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])

    def test_lease_rejects_invalid_speeds_and_expired_data(self):
        now=[10.];lease=ManualLease(lambda:now[0]);lease.update(.15,-.12,.3,10.3)
        self.assertEqual(lease.current(),(.15,-.12,.3));now[0]=10.31;self.assertEqual(lease.current(),(0.,0.,0.))
        self.assertEqual(velocity(.5,.5,1.0),(.5,.5,1.0))
        for x,y,yaw in [(float('nan'),0,0),(.51,0,0),(0,.51,0),(0,0,1.01),(True,0,0),(0,True,0)]:
            with self.assertRaises((ValueError,TypeError)):velocity(x,y,yaw)
        with self.assertRaises(ValueError):lease.update(0.,0.,0.,10.2)

    def test_ui_thread_limits_do_not_leak_into_factory_children(self):
        import json
        from unittest.mock import patch
        saved=json.dumps({'OMP_NUM_THREADS':'6','OPENBLAS_NUM_THREADS':None})
        with patch.dict(os.environ,{'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','_LITE3_FACTORY_THREAD_ENV':saved}):
            child=factory_child_environment(ROS_LOG_DIR='/tmp/test_only')
        self.assertEqual(child['OMP_NUM_THREADS'],'6');self.assertNotIn('OPENBLAS_NUM_THREADS',child)
        self.assertNotIn('_LITE3_FACTORY_THREAD_ENV',child)

    def test_stale_manual_token_and_replayed_sequence_are_rejected(self):
        now=[10.];s=ManualSupervisor(lambda:now[0]);s.phase='armed';s.arm_id='test';s.nonces.append(('nonce',10.));s._write=Mock()
        command=dict(arm_id='test',manual_token='nonce',sequence=1,x=.15,yaw=0.)
        s.drive(command);s._write.assert_called_once()
        self.assertEqual(s._write.call_args.args[0]['y'],0.)
        with self.assertRaises(ValueError):s.drive(command)
        now[0]=10.4;command['sequence']=2
        with self.assertRaises(ValueError):s.drive(command)

    def test_lateral_velocity_is_forwarded_and_bounded(self):
        now=[10.];s=ManualSupervisor(lambda:now[0]);s.phase='armed';s.arm_id='test';s.nonces.append(('nonce',10.));s._write=Mock()
        s.drive(dict(arm_id='test',manual_token='nonce',sequence=1,x=0.,y=-.15,yaw=0.))
        self.assertEqual(s._write.call_args.args[0]['y'],-.15)
        with self.assertRaises(ValueError):
            s.drive(dict(arm_id='test',manual_token='nonce',sequence=2,x=0.,y=-.51,yaw=0.))

    def test_guard_crash_keeps_takeover_blocked_until_zero_fallback_completes(self):
        from unittest.mock import patch
        now=[10.];zero=Mock();s=ManualSupervisor(lambda:now[0],emergency_zero=zero)
        child=Mock();child.poll.return_value=-9;s.child=child;s.phase='armed'
        with patch('ui.backend.console_manual.select.select',return_value=([],[],[])):
            event=s.poll()
        self.assertEqual(event['phase'],'fault_stopping');self.assertTrue(s.busy);zero.assert_called_once()
        for _ in range(100):s.poll()
        zero.assert_called_once()
        s.stop();self.assertTrue(s.busy)
        now[0]=10.6;event=s.poll();self.assertEqual(event['phase'],'disabled');self.assertFalse(s.busy)

    def test_manual_worker_latest_only_and_disable_preempts_drive(self):
        import threading
        worker=ManualWorker(Mock(),Mock(),Mock(),Mock(),threading.Event())
        worker.submit(dict(op='manual_drive',sequence=1))
        worker.submit(dict(op='manual_drive',sequence=2))
        self.assertEqual(worker.latest['sequence'],2);self.assertEqual(worker.overwritten,1)
        worker.submit(dict(op='manual_disable',id='release'))
        worker.submit(dict(op='manual_drive',sequence=3))
        self.assertIsNone(worker.latest);self.assertEqual(worker.disable['id'],'release')

    def test_cancel_during_enable_validation_cannot_arm_later(self):
        supervisor=ManualSupervisor();ticket=supervisor.ticket();supervisor.stop('cancelled')
        with self.assertRaisesRegex(ValueError,'已经取消'):supervisor.start(ticket=ticket)
        self.assertIsNone(supervisor.child)

    def test_manual_worker_continues_while_maintenance_blocks(self):
        import threading
        stopped=threading.Event();seen=[];handled=[]
        supervisor=Mock();supervisor.poll.side_effect=lambda:seen.append(time.monotonic())
        supervisor.poll.return_value=None
        worker=ManualWorker(supervisor,lambda command:handled.append(command),Mock(),Mock(),stopped)
        thread=threading.Thread(target=worker.run);thread.start()
        try:
            time.sleep(.08);before=len(seen)
            worker.submit(dict(op='manual_drive',sequence=1));time.sleep(.6)
            self.assertGreater(len(seen)-before,15)
            self.assertEqual(handled,[dict(op='manual_drive',sequence=1)])
        finally:stopped.set();thread.join(1)

    def test_release_is_idempotent(self):
        host,panel,s,out=self.panel()
        try:
            self.arm_fake(panel);panel.release();panel.release()
            self.assertEqual([m['op'] for m in out],['manual_disable'])
        finally:panel.shutdown();host.close()

    def panel(self):
        messages=[];session=ConsoleSession(messages.append);session.hello('test');session.seen=time.monotonic()
        session.state=dict(token='fresh',navigation_runtime={'idle':True},active_goal=False,task_running=False)
        host=QWidget();layout=QVBoxLayout(host);panel=ManualPanel(session,parent=host);panel.timer.stop();layout.addWidget(panel)
        host.show();host.activateWindow();self.app.processEvents();panel.setFocus();panel.confirm.setChecked(True)
        return host,panel,session,messages

    def arm_fake(self,panel):
        panel.phase='armed';panel.arm_id='fake';panel.token='nonce';panel.token_seen=time.monotonic()
        panel.session.manual_requested=True

    def test_keyboard_needs_deadman_and_release_sends_zero(self):
        host,panel,s,out=self.panel()
        try:
            self.arm_fake(panel)
            panel.keys={Qt.Key_W};panel.drive();self.assertEqual(out[-1]['x'],0.)
            panel.keys.add(Qt.Key_Space);panel.drive();self.assertEqual(out[-1]['x'],.15)
            event=QKeyEvent(QEvent.KeyRelease,Qt.Key_Space,Qt.NoModifier)
            self.assertTrue(panel.eventFilter(panel,event));self.assertEqual(out[-1]['x'],0.)
            self.assertFalse(panel.keys)
        finally:panel.shutdown();host.close()

    def test_strafe_keys_and_speed_buttons_adjust_by_step(self):
        host,panel,s,out=self.panel()
        try:
            self.arm_fake(panel)
            self.assertEqual(panel.speed,.15)
            for key in (Qt.Key_Space,Qt.Key_Q):
                self.assertTrue(panel.eventFilter(panel,QKeyEvent(QEvent.KeyPress,key,Qt.NoModifier)))
            self.assertEqual(out[-1]['x'],0.);self.assertEqual(out[-1]['y'],.15);self.assertEqual(out[-1]['yaw'],0.)
            panel.eventFilter(panel,QKeyEvent(QEvent.KeyRelease,Qt.Key_Q,Qt.NoModifier))
            self.assertEqual(out[-1]['y'],0.)
            panel.eventFilter(panel,QKeyEvent(QEvent.KeyPress,Qt.Key_E,Qt.NoModifier))
            self.assertEqual(out[-1]['y'],-.15)
            panel.fast_button.click();self.assertEqual(panel.speed,.2)
            self.assertIn('0.20 m/s',panel.status.text())
            panel.drive();self.assertAlmostEqual(out[-1]['y'],-.2)
            panel.keys={Qt.Key_Space,Qt.Key_W,Qt.Key_A};panel.drive()
            self.assertAlmostEqual(out[-1]['x'],.2);self.assertAlmostEqual(out[-1]['yaw'],.4)
            panel.slow_button.click();self.assertEqual(panel.speed,.15)
            panel.drive();self.assertAlmostEqual(out[-1]['x'],.15);self.assertAlmostEqual(out[-1]['yaw'],.3)
            for _ in range(5):panel.slow_button.click()
            self.assertEqual(panel.speed,.05);self.assertFalse(panel.slow_button.isEnabled())
            self.assertTrue(panel.fast_button.isEnabled())
            for _ in range(20):panel.fast_button.click()
            self.assertEqual(panel.speed,.5);self.assertFalse(panel.fast_button.isEnabled())
            self.assertTrue(panel.slow_button.isEnabled())
            panel.drive();self.assertAlmostEqual(out[-1]['x'],.5);self.assertAlmostEqual(out[-1]['yaw'],1.0)
        finally:panel.shutdown();host.close()

    def test_typing_in_an_input_does_not_drive_and_focus_loss_disarms(self):
        host,panel,s,out=self.panel();edit=QLineEdit(host)
        try:
            edit.show();edit.setFocus();self.app.processEvents();self.arm_fake(panel)
            before=len(out);e=QKeyEvent(QEvent.KeyPress,Qt.Key_W,Qt.NoModifier)
            self.assertFalse(panel.eventFilter(edit,e));self.assertFalse(any(m['op']=='manual_drive' for m in out[before:]))
            self.assertEqual(out[-1]['op'],'manual_disable')
            self.arm_fake(panel)
            panel.eventFilter(host,QEvent(QEvent.WindowDeactivate))
            self.assertEqual(panel.phase,'releasing');self.assertEqual(out[-1]['op'],'manual_disable')
        finally:panel.shutdown();host.close()

    def test_takeover_waits_for_navigation_exit_and_never_sends_velocity_on_enable(self):
        host,panel,s,out=self.panel()
        try:
            s.state['navigation_runtime']={'idle':False};s.state['navigation_stoppable']=True
            panel.toggle();self.assertEqual(out[-1]['op'],'cancel')
            self.assertFalse(any(m['op']=='manual_enable' for m in out))
            s.pending.clear();s.returning=None;s.state['navigation_runtime']={'idle':True}
            panel.tick();self.assertEqual(out[-1]['op'],'manual_enable')
            self.assertFalse(any(m['op']=='manual_drive' for m in out))
            with self.assertRaises(ValueError):s.require_ready()
        finally:panel.shutdown();host.close()
