"""Lite3 原厂巡检控制台桌面界面。"""
import hashlib
import json
import math
import time
import uuid
from pathlib import Path
from PyQt5.QtCore import Qt,QTimer,QObject,QRunnable,QThreadPool,pyqtSignal
from PyQt5.QtGui import QFont,QColor,QIcon
from PyQt5.QtWidgets import (QApplication,QMainWindow,QWidget,QFrame,QVBoxLayout,QHBoxLayout,
    QLabel,QPushButton,QLineEdit,QComboBox,QDoubleSpinBox,QCheckBox,QStackedWidget,QScrollArea,
    QTableWidget,QTableWidgetItem,QHeaderView,QAbstractItemView,QFileDialog,QMessageBox,QPlainTextEdit,QSplitter)
from .core import ConsoleSession,check_route
from .transport import SSHLink,DemoLink,ROOT
from .canvas import MapCanvas
from .backend.factory_rviz_state import load_local_map,atomic_json
from .backend.factory_console_model import validate_map_point,route_document
from .backend.console_cloud import decode_cloud
from .video import VisionPanel
from .backend.console_readiness import initial_blocker,navigation_blocker
from .map_workflow import finish_map


STYLE='''
QWidget { background:#101b27; color:#dbe5ec; font-size:12px; }
QFrame#top { background:#162331; border-bottom:1px solid #293a49; }
QFrame#rail { background:#111e2c; border-right:1px solid #293a49; }
QFrame#panel { background:#162331; border:1px solid #2b3d4d; border-radius:10px; }
QFrame#card { background:#192a39; border:1px solid #304455; border-radius:8px; }
QLabel { background:transparent; }
QLabel#muted { color:#8da5b7; font-size:11px; }
QLabel#title { color:#eff9ff; font-size:19px; font-weight:600; }
QLabel#section { color:#e2f1f5; font-size:13px; font-weight:600; }
QLabel#badge { color:#73ddc8; background:#143a3a; border:1px solid #28615a; border-radius:10px; padding:5px 12px; }
QLabel#demo { background:#49371f; color:#ffda92; padding:8px 16px; }
QPushButton { background:#223747; border:1px solid #395263; border-radius:6px; padding:8px 12px; }
QPushButton:hover { background:#304d5e; border-color:#67988e; }
QPushButton:checked { background:#17564e; color:#a9f9e7; border-color:#3d9b89; }
QPushButton:disabled { color:#657b8b; background:#1b2b39; border-color:#293d4c; }
QPushButton#primary { background:#249f8c; color:#081e23; border-color:#35bba5; font-weight:600; }
QPushButton#primary:hover { background:#4fcdb6; }
QPushButton#primary:disabled { background:#24483f; color:#648d82; border-color:#315b50; }
QPushButton#danger { background:#3a2630; color:#edb0ac; border-color:#6a4149; }
QPushButton#danger:disabled { color:#6d6571; border-color:#3d333e; }
QLineEdit,QComboBox,QDoubleSpinBox { background:#101f2c; border:1px solid #3a5061; border-radius:5px; padding:6px; selection-background-color:#287c70; }
QLineEdit:focus,QDoubleSpinBox:focus { border-color:#51c5ac; }
QComboBox::drop-down { border:0; width:20px; }
QCheckBox { spacing:7px; background:transparent; }
QCheckBox::indicator { width:15px; height:15px; }
QTableWidget { background:#142331; alternate-background-color:#1b2e3d; border:1px solid #304554; gridline-color:#253a49; }
QHeaderView::section { background:#233848; border:0; color:#a9becb; padding:6px; }
QTableWidget::item:selected { background:#25635b; }
QScrollArea { border:0; background:#162331; }
QScrollBar:vertical { background:#172835; width:7px; }
QScrollBar::handle:vertical { background:#3b5262; border-radius:3px; min-height:24px; }
QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical { height:0; }
QPlainTextEdit { background:#111f2c; border:1px solid #2b4050; border-radius:6px; color:#91aab9; font-size:11px; }
QToolTip { background:#294451; color:white; border:1px solid #527c86; }
'''


class Signals(QObject):
    result=pyqtSignal(object);error=pyqtSignal(str)


class Work(QRunnable):
    def __init__(self,fn):
        super().__init__();self.fn=fn;self.signals=Signals()
    def run(self):
        try:self.signals.result.emit(self.fn())
        except Exception as error:self.signals.error.emit(str(error))


def button(text,fn=None,primary=False,danger=False):
    b=QPushButton(text)
    if primary:b.setObjectName('primary')
    if danger:b.setObjectName('danger')
    if fn:b.clicked.connect(fn)
    return b


def label(text,kind='muted'):
    result=QLabel(text);result.setObjectName(kind);return result


class PoseFields(QWidget):
    def __init__(self,parent=None):
        super().__init__(parent);row=QHBoxLayout(self);row.setContentsMargins(0,0,0,0);row.setSpacing(5)
        self.fields=[]
        for name in ['X / m','Y / m','朝向 / °']:
            column=QVBoxLayout();column.setSpacing(3);column.addWidget(label(name))
            spin=QDoubleSpinBox();spin.setRange(-99999,99999);spin.setDecimals(2);spin.setSingleStep(.1)
            spin.setMinimumWidth(72);column.addWidget(spin);row.addLayout(column);self.fields.append(spin)
        self.fields[2].setRange(-180,180);self.fields[2].setSingleStep(5)
    def value(self):
        x,y,a=[s.value() for s in self.fields];return dict(x=x,y=y,yaw=math.radians(a))
    def set_value(self,point):
        for field,value in zip(self.fields,[point['x'],point['y'],math.degrees(point['yaw'])]):field.setValue(value)


class ConsoleWindow(QMainWindow):
    def __init__(self,demo=False):
        super().__init__();self.demo=demo;self.setWindowTitle('Lite3 · 原厂巡检控制台');self.resize(1460,960)
        self.setMinimumSize(1120,800);self.setStyleSheet(STYLE)
        self.link=DemoLink(self) if demo else SSHLink(self)
        self.session=ConsoleSession(self.link.send)
        self.link.packet.connect(self.packet);self.link.lost.connect(self.disconnected)
        self.map_entries=[];self.route=[];self.last_cloud={};self.mode='single';self.map_serial=0
        self.hash_busy=False;self.verify_id=None
        self.mapping_conversion=False;self.mapping_last_saved=None;self.mapping_requested=set()
        try:self.mapping_converted=set(json.loads((ROOT/'results/completed_mapping_paths.json').read_text()))
        except (OSError,ValueError):self.mapping_converted=set()
        self.build()
        self.load_maps()
        self.refresh()
        self.timer=QTimer(self);self.timer.setInterval(250);self.timer.timeout.connect(self.refresh);self.timer.start()
        if demo:QTimer.singleShot(100,self.connect_robot)

    def build(self):
        shell=QWidget();self.setCentralWidget(shell);layout=QVBoxLayout(shell);layout.setContentsMargins(0,0,0,0);layout.setSpacing(0)
        top=QFrame();top.setObjectName('top');h=QHBoxLayout(top);h.setContentsMargins(24,15,24,15)
        mark=label('L3','title');mark.setStyleSheet('color:#55dbc0;font-size:25px;font-weight:700');h.addWidget(mark)
        title=QVBoxLayout();title.setSpacing(2);title.addWidget(label('Lite3  巡检控制台','title'));title.addWidget(label('原厂建图与导航 · 上层任务交互'))
        h.addLayout(title);h.addStretch();self.nav_status=label('原厂状态待连接','badge');h.addWidget(self.nav_status)
        self.connection_status=label('●  未连接');h.addWidget(self.connection_status);layout.addWidget(top)
        if self.demo:layout.addWidget(label('离线演示  ·  地图为恢复文件，点云和机器人标记为演示数据。全部机器人操作已禁用。','demo'))
        body=QHBoxLayout();body.setContentsMargins(0,0,0,0);body.setSpacing(0);layout.addLayout(body,1)
        rail=QFrame();rail.setObjectName('rail');rail.setFixedWidth(92);r=QVBoxLayout(rail);r.setContentsMargins(10,24,10,18);r.setSpacing(12)
        self.nav_tab=button('◎\n导航任务',lambda:self.page('navigation'));self.nav_tab.setCheckable(True);self.nav_tab.setChecked(True);r.addWidget(self.nav_tab)
        self.mapping_tab=button('◈\n建图观测',lambda:self.page('mapping'));self.mapping_tab.setCheckable(True);r.addWidget(self.mapping_tab)
        r.addStretch();r.addWidget(label('FACTORY\nNDT / Nav2'));body.addWidget(rail)
        center=QWidget();c=QVBoxLayout(center);c.setContentsMargins(18,18,18,14);c.setSpacing(10);body.addWidget(center,1)
        flow=QFrame();flow.setObjectName('panel');fl=QHBoxLayout(flow);fl.setContentsMargins(15,12,15,12)
        self.steps=[]
        for text in ['01  连接','02  地图一致','03  初始位姿','04  执行任务']:
            w=label(text);fl.addWidget(w);self.steps.append(w)
        c.addWidget(flow)
        tools=QHBoxLayout();self.view_title=label('导航地图','section');tools.addWidget(self.view_title);tools.addStretch()
        self.edit_buttons=[]
        for text,mode in [('平移','pan'),('初始位姿','initial'),('目标点','goal'),('巡航点','route')]:
            b=button(text,lambda checked=False,m=mode:self.edit_mode(m));b.setCheckable(True);b.setChecked(mode=='pan');tools.addWidget(b);self.edit_buttons.append((mode,b))
        c.addLayout(tools)
        self.canvas=MapCanvas();self.canvas.pointPicked.connect(self.picked);self.canvas.cursorMoved.connect(self.cursor)
        self.canvas.setMinimumHeight(220)
        self.video=VisionPanel(lambda:self.robot.text().strip(),lambda:self.key.text().strip(),demo=self.demo)
        self.scene_splitter=QSplitter(Qt.Vertical);self.scene_splitter.addWidget(self.canvas);self.scene_splitter.addWidget(self.video)
        self.scene_splitter.setSizes([420,250]);c.addWidget(self.scene_splitter,1)
        bar=QHBoxLayout();self.coordinate=label('X —    Y —');bar.addWidget(self.coordinate);bar.addStretch()
        self.cloud_toggle=QCheckBox('实时点云');self.cloud_toggle.setChecked(True);self.cloud_toggle.toggled.connect(self.show_cloud);bar.addWidget(self.cloud_toggle)
        self.tilt=button('3D 视图',self.toggle_3d);self.tilt.setCheckable(True);bar.addWidget(self.tilt)
        bar.addWidget(button('适应视图',lambda:self.canvas.fit_map()));c.addLayout(bar)
        self.notice=label('选择地图后连接机器狗；复用已运行的原厂雷达与导航。');self.notice.setWordWrap(True);c.addWidget(self.notice)
        self.activity=QPlainTextEdit();self.activity.setReadOnly(True);self.activity.setMaximumHeight(85);self.activity.setMaximumBlockCount(100);c.addWidget(self.activity)
        panel=QFrame();panel.setObjectName('panel');panel.setFixedWidth(365);outer=QVBoxLayout(panel);outer.setContentsMargins(0,0,0,0)
        scroll=QScrollArea();scroll.setWidgetResizable(True);contents=QWidget();p=QVBoxLayout(contents);p.setContentsMargins(16,18,16,16);p.setSpacing(10)
        p.addWidget(label('连接与地图','section'))
        self.robot=QLineEdit('ysc@10.119.1.171');self.robot.setPlaceholderText('用户名@Jetson地址');p.addWidget(self.robot)
        self.key=QLineEdit();self.key.setPlaceholderText('私钥路径（留空使用已有认证）');p.addWidget(self.key)
        self.connect_button=button('连接机器狗',self.connect_robot,primary=True);p.addWidget(self.connect_button)
        self.map_combo=QComboBox();self.map_combo.currentIndexChanged.connect(self.map_changed);p.addWidget(self.map_combo)
        maprow=QHBoxLayout();self.verify_button=button('核验机载三件套',self.verify_map);maprow.addWidget(self.verify_button)
        maprow.addWidget(button('添加地图',self.add_map));p.addLayout(maprow)
        self.prepare_button=button('加载所选地图',self.prepare_navigation);p.addWidget(self.prepare_button)
        self.rviz_button=button('本机 RViz',self.open_local_rviz);p.addWidget(self.rviz_button)
        self.map_state=label('本地地图未核验');self.map_state.setWordWrap(True);p.addWidget(self.map_state)
        self.pages=QStackedWidget();p.addWidget(self.pages)
        nav=QWidget();v=QVBoxLayout(nav);v.setContentsMargins(0,8,0,0);v.setSpacing(10)
        v.addWidget(label('初始位姿','section'));v.addWidget(label('在地图点选并拖动箭头，或输入地图坐标'))
        self.initial_fields=PoseFields();v.addWidget(self.initial_fields)
        self.initial_button=button('设置初始位姿',self.set_initial);v.addWidget(self.initial_button)
        self.pose_state=label('尚未设置初始位姿');v.addWidget(self.pose_state)
        v.addWidget(label('任务编辑','section'));modes=QHBoxLayout()
        self.single_button=button('单点导航',lambda:self.task_mode('single'));self.single_button.setCheckable(True);self.single_button.setChecked(True)
        self.multi_button=button('多点巡航',lambda:self.task_mode('multi'));self.multi_button.setCheckable(True)
        modes.addWidget(self.single_button);modes.addWidget(self.multi_button);v.addLayout(modes)
        self.tasks=QStackedWidget();self.tasks.setFixedHeight(110);v.addWidget(self.tasks)
        single=QWidget();sv=QVBoxLayout(single);sv.setContentsMargins(0,0,0,0)
        self.goal_fields=PoseFields();sv.addWidget(self.goal_fields);sv.addWidget(label('地图点选只编辑目标；点击执行才发送。'));self.tasks.addWidget(single)
        multi=QWidget();mv=QVBoxLayout(multi);mv.setContentsMargins(0,0,0,0);mv.setSpacing(6)
        self.route_combo=QComboBox();self.route_combo.currentIndexChanged.connect(self.choose_route);mv.addWidget(self.route_combo)
        self.route_table=QTableWidget(0,4);self.route_table.setHorizontalHeaderLabels(['点','X / m','Y / m','角度'])
        self.route_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch);self.route_table.verticalHeader().hide()
        self.route_table.setSelectionBehavior(QAbstractItemView.SelectRows);self.route_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.route_table.setMaximumHeight(155);self.route_table.setMinimumHeight(95);mv.addWidget(self.route_table)
        edits=QHBoxLayout()
        for title,fn in [('上移',lambda:self.move_route(-1)),('下移',lambda:self.move_route(1)),('删除',self.remove_route),('保存',self.save_route)]:edits.addWidget(button(title,fn))
        mv.addLayout(edits);mv.addWidget(label('虚线仅表示点位顺序；路径由原厂规划。'));self.tasks.addWidget(multi)
        self.action_panel=QWidget();actions=QVBoxLayout(self.action_panel);actions.setContentsMargins(16,10,16,16);actions.setSpacing(8)
        self.operator=QCheckBox('定位、净空及原厂自主模式已确认');actions.addWidget(self.operator)
        self.execute_button=button('执行单点导航',self.execute,primary=True);actions.addWidget(self.execute_button)
        controls=QHBoxLayout();self.cancel_goal=button('取消当前点',self.cancel,danger=True);self.cancel_route=button('取消多点巡航',self.cancel,danger=True)
        controls.addWidget(self.cancel_goal);controls.addWidget(self.cancel_route);actions.addLayout(controls)
        self.home_button=button('↶  一键返回初始点',self.return_home);actions.addWidget(self.home_button)
        self.stop_button=button('结束当前导航进程',self.finish_navigation);actions.addWidget(self.stop_button)
        self.pages.addWidget(nav)
        mapping=QWidget();ml=QVBoxLayout(mapping);ml.setContentsMargins(0,8,0,0);ml.setSpacing(14)
        ml.addWidget(label('原厂建图点云','section'))
        info=label('显示现场正在运行的 Faster-LIO 输出。\n点云保留 XYZ，可俯视或旋转观察高度。');info.setWordWrap(True);ml.addWidget(info)
        self.mapping_state=label('等待 /cloud_registered');self.mapping_state.setWordWrap(True);ml.addWidget(self.mapping_state)
        self.mapping_name=QLineEdit('indoor_'+time.strftime('%Y%m%d_%H%M%S'));ml.addWidget(self.mapping_name)
        self.mapping_confirm=QCheckBox('机器狗静止，导航已结束；扫图由现场遥控');ml.addWidget(self.mapping_confirm)
        self.mapping_start=button('开始原厂建图',self.start_mapping,primary=True);ml.addWidget(self.mapping_start)
        self.mapping_stop=button('保存并结束建图',self.stop_mapping);ml.addWidget(self.mapping_stop)
        self.mapping_retry=button('转换并同步已保存地图',self.convert_saved_map);ml.addWidget(self.mapping_retry)
        self.mapping_progress=label('新地图保存在独立目录，不覆盖已有地图');self.mapping_progress.setWordWrap(True);ml.addWidget(self.mapping_progress)
        ml.addWidget(button('清空显示历史',self.clear_cloud_history))
        info=label('鼠标右键拖拽旋转 · 滚轮缩放\n仅缓存显示点，不修改原厂地图或建图参数。');info.setWordWrap(True);ml.addWidget(info)
        reason=label('原厂 Faster-LIO 独立保存副本；停止后自动下载、原厂栅格转换及校验同步。');reason.setWordWrap(True);ml.addWidget(reason)
        ml.addStretch();self.pages.addWidget(mapping)
        p.addStretch();scroll.setWidget(contents);scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        outer.addWidget(scroll,1);outer.addWidget(self.action_panel);body.addWidget(panel)
        self.footer=label('  离线编辑可用  ·  不自动连接，不启动原厂进程，不重放任务');self.footer.setMinimumHeight(28);layout.addWidget(self.footer)
        if not self.demo:QTimer.singleShot(500,self.video.connect_streams)

    def guarded(self,fn):
        try:return fn()
        except Exception as error:self.log(str(error));self.notice.setText(str(error));return None

    def work(self,fn,done):
        task=Work(fn);task.signals.result.connect(done);task.signals.error.connect(lambda e:self.log(e));QThreadPool.globalInstance().start(task)

    def log(self,text):
        self.activity.appendPlainText(time.strftime('%H:%M:%S')+'  '+str(text))

    def load_maps(self):
        self.map_combo.blockSignals(True)
        for path in sorted((ROOT/'maps/factory').glob('*.yaml')):
            if path.with_suffix('.pcd').is_file():self.map_entries.append(path);self.map_combo.addItem(path.stem)
        self.map_combo.blockSignals(False)
        i=next((i for i,p in enumerate(self.map_entries) if p.stem=='lite3_indoor_20261208_095503'),0)
        self.map_combo.setCurrentIndex(i)
        if self.session.selected is None and self.map_entries:self.map_changed(i)

    def map_changed(self,index):
        if not 0<=index<len(self.map_entries):return
        previous=self.session.selected
        def choose():
            path=self.map_entries[index];local=load_local_map(path)
            self.session.choose_map(path.stem,local);self.map_serial+=1;self.route=[]
            self.operator.setChecked(False)
            self.canvas.initial=None;self.canvas.target=None;self.canvas.pose=None;self.canvas.path=[];self.canvas.clouds.pop('navigation',None)
            self.canvas.set_map(local);self.refresh_route();self.load_routes()
            if self.demo:self.link.local_map=local
            self.log('所选地图：'+path.stem+'；未切换机载地图')
        self.guarded(choose)
        if previous and self.session.selected is previous:
            self.map_combo.blockSignals(True);self.map_combo.setCurrentText(previous[0]);self.map_combo.blockSignals(False)

    def add_map(self):
        filename,_=QFileDialog.getOpenFileName(self,'选择本地地图 YAML',str(ROOT/'maps'),'地图 (*.yaml *.yml)')
        if filename:
            p=Path(filename);self.map_entries.append(p);self.map_combo.addItem(p.stem);self.map_combo.setCurrentIndex(len(self.map_entries)-1)

    def connect_robot(self):
        if self.session.connected:
            self.link.close();return
        self.connect_button.setEnabled(False);self.connect_button.setText('正在连接…')
        try:self.link.connect_robot(self.robot.text().strip(),self.key.text().strip())
        except Exception as error:self.disconnected(str(error))

    def disconnected(self,message):
        self.session.disconnect();self.canvas.pose=None;self.canvas.path=[];self.canvas.clouds.clear();self.canvas.history=None
        self.operator.setChecked(False)
        self.hash_busy=False;self.verify_id=None
        self.connect_button.setEnabled(True);self.connect_button.setText('连接机器狗');self.log(message);self.refresh()

    def packet(self,message):
        if message.get('type')=='reply' and message.get('id')==self.verify_id:self.verify_id=None
        if message.get('type')=='hello':
            selected=self.session.selected;self.session.hello(message['epoch']);self.connect_button.setEnabled(True);self.connect_button.setText('断开连接')
            if selected:self.session.choose_map(*selected)
            self.log('适配器已连接；选择并核验地图后，点击加载所选地图')
        elif message.get('type')=='cloud' and message.get('epoch')==self.session.epoch:
            try:
                points=decode_cloud(message);self.canvas.cloud(message['kind'],points,message['frame']);self.last_cloud[message['kind']]=time.monotonic()
            except Exception as error:self.log('点云帧已丢弃：'+str(error))
        else:self.session.receive(message)
        self.refresh()

    def verify_map(self):
        if not self.session.selected:return
        if self.hash_busy or self.verify_id:return
        self.hash_busy=True
        name,local=self.session.selected;serial=self.map_serial;self.log('正在核对本地与机载地图三件套…')
        def hash_local():
            paths={'yaml':Path(local['yaml']),'pgm':Path(local['image']),'pcd':Path(local['yaml']).with_suffix('.pcd')}
            hashes={}
            for suffix,path in paths.items():
                before=path.stat();h=hashlib.sha256()
                with path.open('rb') as stream:
                    for block in iter(lambda:stream.read(1024*1024),b''):h.update(block)
                after=path.stat()
                if (before.st_size,before.st_mtime_ns)!=(after.st_size,after.st_mtime_ns):raise ValueError('本地地图正在变化，请重试')
                hashes[suffix]=h.hexdigest()
            if hashes['yaml']!=local['yaml_sha256'] or hashes['pgm']!=local['pgm_sha256']:raise ValueError('本地地图已更改，请重新选择地图')
            return hashes
        def done(hashes):
            self.hash_busy=False
            if serial==self.map_serial:self.verify_id=self.guarded(lambda:self.session.command('verify_map',map_name=name,hashes=hashes))
        def failed(error):
            self.hash_busy=False;self.log(error)
        task=Work(hash_local);task.signals.result.connect(done);task.signals.error.connect(failed);QThreadPool.globalInstance().start(task)

    def page(self,context):
        self.canvas.set_context(context);mapping=context=='mapping';self.pages.setCurrentIndex(int(mapping))
        self.action_panel.setVisible(not mapping)
        self.nav_tab.setChecked(not mapping);self.mapping_tab.setChecked(mapping);self.view_title.setText('原厂实时建图' if mapping else '导航地图')
        self.tilt.setChecked(self.canvas.tilted)
        for mode,b in self.edit_buttons:b.setEnabled(not mapping)
        self.notice.setText('复用现场原厂 Faster-LIO；显示抽样不参与建图计算。' if mapping else '选择编辑工具，在地图按下并拖动确定位置和朝向。')

    def edit_mode(self,mode):
        if self.canvas.context=='mapping':return
        self.canvas.mode=mode;self.canvas.tilted=False;self.tilt.setChecked(False)
        for m,b in self.edit_buttons:b.setChecked(m==mode)
        if mode=='route':self.task_mode('multi',False)
        elif mode=='goal':self.task_mode('single',False)
        self.canvas.update()

    def task_mode(self,mode,edit=True):
        self.mode=mode;self.tasks.setCurrentIndex(int(mode=='multi'));self.single_button.setChecked(mode=='single');self.multi_button.setChecked(mode=='multi')
        self.tasks.setFixedHeight(255 if mode=='multi' else 110)
        self.execute_button.setText('执行单点导航' if mode=='single' else '执行原厂多点巡航')
        if edit:self.edit_mode('goal' if mode=='single' else 'route')

    def picked(self,point):
        if not self.session.selected:return
        def apply():
            validate_map_point(point,self.session.selected[1])
            if self.canvas.mode=='initial':self.initial_fields.set_value(point)
            elif self.canvas.mode=='goal':self.goal_fields.set_value(point);self.canvas.target=point
            elif self.canvas.mode=='route':
                if self.session.busy:raise ValueError('任务执行期间不能修改路线')
                if len(self.route)>=200:raise ValueError('巡航点最多 200 个')
                self.route.append(point);self.refresh_route()
        self.guarded(apply);self.canvas.update()

    def set_initial(self):
        def send():
            point=validate_map_point(self.initial_fields.value(),self.session.selected[1])
            self.operator.setChecked(False)
            self.session.set_initial(point)
        self.guarded(send)

    def execute(self):
        def send():
            if self.mode=='multi':
                document=route_document(self.session.selected[0],self.session.selected[1]['descriptor'],self.route)
                route=check_route(document,*self.session.selected)
                self.session.navigate(route=route,confirmed=self.operator.isChecked())
            else:
                point=validate_map_point(self.goal_fields.value(),self.session.selected[1]);self.canvas.target=point
                self.session.navigate(point=point,confirmed=self.operator.isChecked())
        self.guarded(send)

    def cancel(self):self.guarded(self.session.cancel)
    def return_home(self):self.guarded(lambda:self.session.return_home(self.operator.isChecked()))
    def finish_navigation(self):self.guarded(self.session.finish_navigation)

    def refresh_route(self):
        self.route_table.setRowCount(len(self.route))
        for i,p in enumerate(self.route):
            for col,value in enumerate([str(i+1),'%.2f'%p['x'],'%.2f'%p['y'],'%.0f°'%math.degrees(p['yaw'])]):self.route_table.setItem(i,col,QTableWidgetItem(value))
        self.canvas.route=self.route;self.canvas.update()

    def move_route(self,delta):
        if self.session.busy:return
        i=self.route_table.currentRow();j=i+delta
        if 0<=i<len(self.route) and 0<=j<len(self.route):self.route[i],self.route[j]=self.route[j],self.route[i];self.refresh_route();self.route_table.selectRow(j)
    def remove_route(self):
        i=self.route_table.currentRow()
        if not self.session.busy and 0<=i<len(self.route):self.route.pop(i);self.refresh_route()

    def save_route(self):
        def save():
            name,local=self.session.selected;doc=route_document(name,local['descriptor'],self.route);check_route(doc,name,local)
            directory=ROOT/'ui/routes';directory.mkdir(exist_ok=True)
            path=directory/(name+'_'+time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]+'.json')
            atomic_json(path,doc);self.load_routes();self.log('路线已保存：'+path.name)
        self.guarded(save)

    def load_routes(self):
        self.route_combo.blockSignals(True);self.route_combo.clear();self.route_combo.addItem('新建路线 · 在地图添加巡航点',None)
        if self.session.selected:
            for path in sorted((ROOT/'ui/routes').glob('*.json')):
                try:
                    doc=json.loads(path.read_text());check_route(doc,*self.session.selected)
                    self.route_combo.addItem(path.stem,str(path))
                except (ValueError,KeyError,TypeError):pass
        self.route_combo.blockSignals(False)

    def choose_route(self,index):
        path=self.route_combo.itemData(index)
        if not path or self.session.busy:return
        def load():
            self.route=check_route(json.loads(Path(path).read_text()),*self.session.selected);self.refresh_route();self.log('已加载路线，仅更新编辑点位，未执行')
        self.guarded(load)

    def prepare_navigation(self):
        self.guarded(lambda:self.session.command('prepare_navigation'))

    def open_local_rviz(self):
        if not self.session.selected:return
        import subprocess
        command=['bash',str(ROOT/'navigation/start_local_rviz.sh'),str(self.session.selected[1]['yaml'])]
        if self.canvas.context=='mapping':command+=['--mapping']
        with (ROOT/'results/local_rviz_launcher.log').open('ab') as log:
            subprocess.Popen(command,cwd=str(ROOT),stdout=log,stderr=log,start_new_session=True)
        self.log('已请求启动虚拟机本机 RViz；渲染不在 Jetson')

    def start_mapping(self):
        self.guarded(lambda:self.session.command('start_mapping',name=self.mapping_name.text().strip(),operator_confirmed=self.mapping_confirm.isChecked()))

    def stop_mapping(self):
        self.guarded(lambda:self.session.command('stop_mapping'))

    def convert_saved_map(self):
        if not self.mapping_last_saved or self.mapping_conversion:return
        self.mapping_conversion=True;artifact=dict(self.mapping_last_saved)
        self.mapping_progress.setText('正在下载 PCD、原厂栅格转换、ROS 回读及地图同步…')
        task=Work(lambda:finish_map(artifact,self.robot.text().strip()))
        def done(result):
            self.mapping_conversion=False;self.mapping_progress.setText('已保存并同步：'+result['name'])
            self.mapping_converted.add(artifact['path'])
            atomic_json(ROOT/'results/completed_mapping_paths.json',sorted(self.mapping_converted))
            path=Path(result['yaml'])
            if path not in self.map_entries:self.map_entries.append(path);self.map_combo.addItem(path.stem)
            self.log('地图三件套已同步：'+result['yaml']+'；导航尚未加载该图')
        def failed(error):
            self.mapping_conversion=False;self.mapping_progress.setText('转换或同步未完成：'+str(error)+'；原始 PCD 已保留，可重试')
            self.log(str(error))
        task.signals.result.connect(done);task.signals.error.connect(failed);QThreadPool.globalInstance().start(task)

    def toggle_3d(self):
        self.canvas.tilted=self.tilt.isChecked();self.canvas.mode='pan';self.canvas.update()
        for m,b in self.edit_buttons:b.setChecked(m=='pan')
    def show_cloud(self,value):self.canvas.show_cloud=value;self.canvas.update()
    def clear_cloud_history(self):self.canvas.history=None;self.canvas.update()
    def cursor(self,x,y):self.coordinate.setText('X %.2f m    Y %.2f m'%(x,y))

    def refresh(self):
        self.session.tick();s=self.session.state;fresh=self.session.fresh;live=fresh and not self.demo
        self.connection_status.setText('●  演示' if self.demo else '●  已连接' if fresh else '●  未连接 / 状态过期')
        ready=bool(s.get('navigation_active') and s.get('action_ready') and s.get('localization',{}).get('ready'))
        nav_text=('定位导航已确认' if ready else '等待 NDT 定位确认' if s.get('factory_runtime') else '原厂导航未加载')
        self.nav_status.setText('离线演示' if self.demo else '原厂建图中' if s.get('mapping',{}).get('active') else nav_text)
        d=self.session.selected[1]['descriptor'] if self.session.selected else None
        title='地图三件套一致 · 已加载匹配' if self.session.verified else '三件套已核验，等待原厂加载相同地图' if s.get('map_files_verified') else '地图三件套未核验'
        if self.demo:title='演示地图 · 未进行机载核验'
        self.map_state.setText(title+('\n%d × %d · %.2f m/格'%(d['width'],d['height'],d['resolution']) if d else ''))
        self.pose_state.setText('初始点已保存 · NDT 定位已确认' if self.session.initial_ready and s.get('pose') else s.get('localization',{}).get('reason','已发送初始位姿，等待 NDT 定位确认') if self.session.initial is not None else '尚未设置初始位姿')
        self.canvas.pose=s.get('pose') if fresh else None;self.canvas.path=s.get('path',[]) if fresh else []
        self.canvas.initial=self.session.initial
        self.canvas.allow_nav_cloud=bool(self.demo or self.session.initial_ready)
        self.map_combo.setEnabled(not self.session.busy and not self.session.returning and not self.hash_busy and not self.verify_id)
        self.verify_button.setEnabled(live and not self.session.busy and not self.hash_busy and not self.verify_id)
        self.verify_button.setText('读取本地地图…' if self.hash_busy else '机载核验中…' if self.verify_id else '核验机载三件套')
        initial_reason=initial_blocker(s,self.session.verified,live,self.session.busy)
        self.initial_button.setEnabled(not initial_reason)
        self.initial_button.setToolTip(initial_reason or '发布到原厂 /initialpose，然后等待 NDT 确认')
        self.prepare_button.setEnabled(live and bool(s.get('map_files_verified')) and not self.session.busy and not s.get('mapping',{}).get('active'))
        self.prepare_button.setToolTip('核验后加载当前地图；复用原厂雷达和定位导航，不发送目标')
        self.rviz_button.setEnabled(bool(self.session.selected) and not self.demo)

        try:self.session.require_ready();can_run=live and not self.session.busy and not self.session.returning and not self.session.uncertain
        except ValueError:can_run=False
        execute_reason=navigation_blocker(s,self.session.verified,live,self.session.initial_ready,self.session.busy)
        if not execute_reason and self.session.uncertain:execute_reason='上次目标状态不确定，请先取消并确认'
        if not execute_reason and self.session.returning:execute_reason='正在处理取消或返回初始点'
        if not execute_reason and not self.operator.isChecked():execute_reason='请先勾选定位、净空及原厂自主模式已确认'
        if not execute_reason and self.mode=='multi' and not self.route:execute_reason='请添加巡航点或选择已保存路线'
        self.execute_button.setEnabled(not execute_reason)
        self.execute_button.setToolTip(execute_reason or '向原厂 Nav2 发送一次目标请求')
        self.notice.setText(execute_reason or '定位与地图已确认，可执行原厂导航')

        self.home_button.setEnabled(can_run and self.operator.isChecked() or (live and self.session.initial_ready and self.session.verified and ready and self.operator.isChecked() and not self.session.returning and not self.session.pending))
        cancel_available=self.session.connected and not self.demo
        self.cancel_goal.setEnabled(cancel_available and (not fresh or not s.get('task_running')))
        self.cancel_route.setEnabled(cancel_available and (not fresh or bool(s.get('task_running'))))
        self.stop_button.setEnabled(live and bool(s.get('navigation_stoppable',s.get('factory_runtime'))) and not self.session.returning)
        statuses=[fresh,self.session.verified,self.session.initial_ready and bool(s.get('pose')),bool(s.get('active_goal') or s.get('task_running'))]
        for step,done in zip(self.steps,statuses):step.setStyleSheet('color:'+('#63d9bf' if done else '#7792a4'))
        cloud=self.canvas.clouds.get('mapping');valid=bool(cloud and time.monotonic()-cloud[1]<2)
        self.mapping_state.setText(('收到原厂点云\n坐标系：%s\n当前帧：%d 点 · 显示历史：%d 点'%(cloud[2],len(cloud[0]),len(self.canvas.history) if self.canvas.history is not None else 0)) if valid else '等待 /cloud_registered\n请确认现场原厂 Faster-LIO 正在运行')
        mapping=s.get('mapping',{});mapping_active=bool(mapping.get('active'))
        self.mapping_start.setEnabled(live and not mapping_active and not s.get('factory_runtime') and not self.mapping_conversion and self.mapping_confirm.isChecked())
        self.mapping_start.setToolTip('请先结束当前导航' if s.get('factory_runtime') else '在独立目录启动原厂 Faster-LIO')
        self.mapping_stop.setEnabled(live and mapping_active and mapping.get('phase')!='saving')
        self.mapping_name.setEnabled(not mapping_active and not self.mapping_conversion)
        self.mapping_retry.setEnabled(bool(self.mapping_last_saved) and not self.mapping_conversion and not mapping_active)
        if mapping.get('phase')=='saved' and mapping.get('path'):
            self.mapping_last_saved=dict(mapping)
            if mapping['path'] not in self.mapping_converted and mapping['path'] not in self.mapping_requested and not self.mapping_conversion:
                self.mapping_requested.add(mapping['path']);QTimer.singleShot(0,self.convert_saved_map)
        if mapping.get('phase')=='failed':self.mapping_progress.setText('建图失败，数据已保留：'+mapping.get('error','请检查日志'))
        elif mapping_active:self.mapping_progress.setText('正在保存 PCD，请等待正常退出' if mapping.get('phase')=='saving' else '原厂 Faster-LIO 建图中 · 独立保存目录')
        if self.session.returning:self.notice.setText('正在取消原厂目标与巡航；等待退出确认后继续。')
        if fresh and not self.demo:
            self.footer.setText('  '+('原厂导航已就绪' if ready else '原厂导航未运行或未通过链路核验')+
                '  ·  '+('雷达输入更新中' if s.get('mapping_inputs',{}).get('lidar') else '雷达暂无新数据')+
                '  ·  取消应答后仍需确认实体停止')
        while self.session.events:self.log(self.session.events.pop(0))
        self.canvas.update()

    def closeEvent(self,event):
        if self.session.busy or self.session.returning or self.session.uncertain or self.session.state.get('mapping',{}).get('active') or self.mapping_conversion:
            reply=QMessageBox.question(self,'机载任务仍可能运行','关闭界面不会取消机载任务。请确认现场已接管。继续关闭？',QMessageBox.Yes|QMessageBox.No,QMessageBox.No)
            if reply!=QMessageBox.Yes:event.ignore();return
        self.link.close();event.accept()
        self.video.shutdown()
