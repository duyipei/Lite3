"""Explicit low-speed keyboard takeover; all output uses the factory adapter."""
import time
import uuid
from PyQt5.QtCore import Qt,QTimer,QEvent
from PyQt5.QtWidgets import (QWidget,QVBoxLayout,QHBoxLayout,QLabel,QPushButton,QCheckBox,
    QApplication,QLineEdit,QAbstractSpinBox,QPlainTextEdit,QComboBox)
from .backend.console_manual import (LINEAR_SPEED,LATERAL_SPEED,ANGULAR_SPEED,
    SPEED_STEP,MIN_LINEAR_SPEED,LEASE_SECONDS)


class ManualPanel(QWidget):
    def __init__(self,session,demo=False,parent=None):
        super().__init__(parent);self.session=session;self.demo=demo
        self.phase='disabled';self.keys=set();self.token=None;self.arm_id='';self.sequence=0
        self.closed=False
        self.last_remote_phase=None
        self.enable_id=None;self.started=0.;self.last_send=0.;self.token_seen=-1e9
        layout=QVBoxLayout(self);layout.setContentsMargins(0,5,0,0);layout.setSpacing(5)
        self.confirm=QCheckBox('已确认现场净空、遥控器允许 ROS 控制');layout.addWidget(self.confirm)
        self.button=QPushButton('人工接管 · WASD');self.button.clicked.connect(self.toggle);layout.addWidget(self.button)
        self.button.setToolTip('先取消任务并结束导航，再启用低速键盘；不会自动恢复原任务')
        self.speed=round(min(.15,LINEAR_SPEED),2);self.speed_step=SPEED_STEP
        speed_row=QHBoxLayout();speed_row.setSpacing(4)
        self.slow_button=QPushButton(f'-{SPEED_STEP:.2f}');self.slow_button.setFocusPolicy(Qt.NoFocus)
        self.slow_button.setAccessibleName('手动减速');self.slow_button.setToolTip(f'每按一次速度减少 {SPEED_STEP:.2f} m/s')
        self.slow_button.clicked.connect(lambda:self.change_speed(-SPEED_STEP))
        self.fast_button=QPushButton(f'+{SPEED_STEP:.2f}');self.fast_button.setFocusPolicy(Qt.NoFocus)
        self.fast_button.setAccessibleName('手动加速');self.fast_button.setToolTip(f'每按一次速度增加 {SPEED_STEP:.2f} m/s')
        self.fast_button.clicked.connect(lambda:self.change_speed(SPEED_STEP))
        self.speed_label=QLabel();self.speed_label.setObjectName('muted')
        speed_row.addWidget(self.slow_button);speed_row.addWidget(self.speed_label,1);speed_row.addWidget(self.fast_button)
        layout.addLayout(speed_row);self.set_speed(self.speed)
        self.status=QLabel('接管会结束当前导航，不自动恢复任务。');self.status.setWordWrap(True);layout.addWidget(self.status)
        self.status.setObjectName('muted')
        help_label=QLabel(f'接管将取消任务并结束导航，不自动恢复。\n按住空格 + W/S 前后，A/D 转向，Q/E 左右平移。松开停止，Esc 退出。\n每按一次 -/+{SPEED_STEP:.2f} 调速（{MIN_LINEAR_SPEED:.2f}–{LINEAR_SPEED:.2f} m/s，转向按比例）。遥控器可随时接管。')
        help_label.setObjectName('muted');help_label.setWordWrap(True)
        help_label.hide();layout.insertWidget(0,help_label)
        self.confirm.toggled.connect(help_label.setVisible)
        self.setFocusPolicy(Qt.StrongFocus)
        QApplication.instance().installEventFilter(self)
        self.timer=QTimer(self);self.timer.setInterval(50);self.timer.timeout.connect(self.tick);self.timer.start()
        self.confirm.toggled.connect(lambda checked:self.release('现场确认已取消') if not checked else None)

    def armed_status(self):
        return f'键盘接管已启用 · {self.speed:.2f} m/s · 空格+W/S 前后，A/D 转向，Q/E 平移'

    def change_speed(self,delta):
        self.set_speed(round(self.speed+delta,2))

    def set_speed(self,value):
        self.speed=round(max(MIN_LINEAR_SPEED,min(LINEAR_SPEED,value)),2)
        scale=self.speed/LINEAR_SPEED
        self.speed_label.setText(f'速度 {self.speed:.2f} m/s')
        self.speed_label.setToolTip(f'前进/平移 {self.speed:.2f} m/s，转向 {ANGULAR_SPEED*scale:.2f} rad/s，范围 {MIN_LINEAR_SPEED:.2f}–{LINEAR_SPEED:.2f} m/s')
        self.slow_button.setEnabled(self.speed>MIN_LINEAR_SPEED+1e-9)
        self.fast_button.setEnabled(self.speed<LINEAR_SPEED-1e-9)
        if self.phase=='armed':self.status.setText(self.armed_status())

    def toggle(self):
        if self.phase!='disabled':self.release();return
        if self.demo or not self.session.fresh or not self.confirm.isChecked():return
        try:
            if self.session.returning:raise ValueError('请等待当前取消或退出操作完成')
            self.keys.clear();self.token=None;self.session.manual_requested=True
            self.phase='waiting_navigation_exit';self.started=time.monotonic()
            self.status.setText('正在取消任务并结束原厂导航，确认退出后才启用键盘。')
            if not self.session.state.get('navigation_runtime',{}).get('idle'):
                self.session.finish_navigation()
        except ValueError as error:self.forget(str(error))

    def receive(self,message):
        if self.closed:return
        if message.get('epoch')!=self.session.epoch:return
        if message.get('type')=='reply' and message.get('id')==self.enable_id:
            self.enable_id=None
            if not message.get('ok'):self.forget(message.get('message','接管失败'))
            return
        if message.get('type')=='manual_event':
            phase=message.get('phase')
            if phase!=self.last_remote_phase:
                self.session.events.append('人工接管：'+message.get('reason',phase or '状态未知'))
                if message.get('log_path'):self.session.events.append('接管日志：'+message['log_path'])
                self.last_remote_phase=phase
            if phase=='armed' and self.phase in ('starting','armed'):
                if self.phase!='armed':self.keys.clear();self.setFocus(Qt.OtherFocusReason)
                self.phase='armed';self.arm_id=message['arm_id'];self.token=message['manual_token'];self.token_seen=time.monotonic()
                self.status.setText(self.armed_status())
            elif phase=='disabled' and self.phase!='disabled':self.forget(message.get('reason','人工接管已退出'))
            elif phase=='fault_stopping':
                self.keys.clear();self.token=None;self.phase='releasing';self.status.setText(message.get('reason','正在归零'))
        if message.get('type')=='state' and self.phase in ('armed','releasing'):
            m=message.get('manual_control',{})
            if m.get('phase')=='disabled':self.forget(m.get('reason','人工接管已退出'))

    def drive(self):
        if self.phase!='armed' or not self.token or time.monotonic()-self.token_seen>=LEASE_SECONDS:return
        x=y=yaw=0.
        if Qt.Key_Space in self.keys:
            lateral=LATERAL_SPEED/LINEAR_SPEED*self.speed
            angular=ANGULAR_SPEED/LINEAR_SPEED*self.speed
            x=self.speed*((Qt.Key_W in self.keys)-(Qt.Key_S in self.keys))
            y=lateral*((Qt.Key_Q in self.keys)-(Qt.Key_E in self.keys))
            yaw=angular*((Qt.Key_A in self.keys)-(Qt.Key_D in self.keys))
        self.sequence+=1
        self.session.send(dict(op='manual_drive',id=uuid.uuid4().hex,epoch=self.session.epoch,
            arm_id=self.arm_id,manual_token=self.token,sequence=self.sequence,x=x,y=y,yaw=yaw))
        self.last_send=time.monotonic()

    def release(self,reason='已请求退出人工接管'):
        self.keys.clear()
        if self.phase in ('disabled','releasing'):return
        self.session.events.append('释放人工接管：'+reason)
        if self.phase=='waiting_navigation_exit':
            # Cancellation already requested is not undone or replayed.
            self.forget('已退出键盘接管申请；未自动恢复导航任务');return
        self.phase='releasing';self.token=None;self.status.setText('正在归零并释放人工接管…')
        if self.session.connected:
            try:self.session.command('manual_disable',release_reason=reason)
            except ValueError:pass
        else:self.forget('控制连接已断开；独立看门狗将归零')

    def forget(self,reason='人工接管未启用'):
        if self.phase!='disabled':self.session.events.append('人工接管退出：'+reason)
        self.keys.clear();self.token=None;self.phase='disabled';self.enable_id=None
        self.session.manual_requested=False;self.status.setText(reason)

    def tick(self):
        if self.closed:return
        live=self.session.fresh and not self.demo
        self.button.setEnabled(live and (self.confirm.isChecked() or self.phase!='disabled'))
        self.button.setText('退出键盘接管' if self.phase=='armed' else '取消接管' if self.phase!='disabled' else '人工接管 · WASD')
        if self.phase=='disabled':return
        if not live:
            self.release('UI 连接状态已过期');return
        if self.phase=='waiting_navigation_exit':
            if self.session.exit_unconfirmed or self.session.uncertain:
                self.forget('导航停止尚未确认，未启用键盘控制');return
            if time.monotonic()-self.started>30:
                self.forget('导航退出超时，未启用键盘控制');return
            if (self.session.state.get('navigation_runtime',{}).get('idle') and not self.session.busy
                    and not self.session.returning and not self.session.pending):
                try:
                    self.enable_id=self.session.command('manual_enable',operator_confirmed=True)
                    self.phase='starting';self.started=time.monotonic();self.status.setText('等待独立手动看门狗就绪…')
                except ValueError as error:self.forget(str(error))
        elif self.phase=='starting' and time.monotonic()-self.started>12:
            self.release('看门狗启动超时')
        elif self.phase=='armed' and time.monotonic()-self.last_send>=.1:
            try:self.drive()
            except ValueError:self.release()

    def eventFilter(self,watched,event):
        if self.phase!='armed':return False
        if event.type()==QEvent.FocusIn and isinstance(watched,(QLineEdit,QAbstractSpinBox,QPlainTextEdit,QComboBox)):
            self.release('焦点进入输入或日志控件');return False
        if event.type() in (QEvent.ApplicationDeactivate,QEvent.WindowDeactivate) and (watched is self.window() or event.type()==QEvent.ApplicationDeactivate):
            self.release('控制窗口失去前台焦点');return False
        if event.type() not in (QEvent.KeyPress,QEvent.KeyRelease):return False
        if not self.window().isActiveWindow():return False
        key=event.key()
        if key not in (Qt.Key_W,Qt.Key_A,Qt.Key_S,Qt.Key_D,Qt.Key_Q,Qt.Key_E,Qt.Key_Space,Qt.Key_Escape):return False
        if isinstance(QApplication.focusWidget(),(QLineEdit,QAbstractSpinBox,QPlainTextEdit,QComboBox)):
            self.release('焦点位于输入或日志控件');return False
        if event.isAutoRepeat():return True
        if key==Qt.Key_Escape:self.release('按下 Esc');return True
        if event.type()==QEvent.KeyPress:self.keys.add(key)
        else:
            self.keys.discard(key)
            if key==Qt.Key_Space:self.keys.clear()
        try:self.drive()
        except ValueError:self.release()
        return True

    def shutdown(self):
        if self.closed:return
        self.closed=True
        self.release('界面关闭');self.timer.stop();QApplication.instance().removeEventFilter(self)
