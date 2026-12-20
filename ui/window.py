"""Lite3 原厂巡检控制台桌面界面。"""
import hashlib
import json
import math
import os
import time
import uuid
from pathlib import Path
from PyQt5.QtCore import QSettings,Qt,QTimer,QObject,QRunnable,QSignalBlocker,QThreadPool,pyqtSignal
from PyQt5.QtGui import QFont,QColor,QIcon,QPixmap,QImage
from PyQt5.QtWidgets import (QApplication,QMainWindow,QWidget,QFrame,QVBoxLayout,QHBoxLayout,
    QLabel,QPushButton,QSlider,QLineEdit,QComboBox,QDoubleSpinBox,QCheckBox,QStackedWidget,QScrollArea,
    QTableWidget,QTableWidgetItem,QHeaderView,QAbstractItemView,QFileDialog,QMessageBox,QPlainTextEdit,QSplitter)
from .core import ConsoleSession,check_route
from .transport import SSHLink,DemoLink,ROOT
from .canvas import MapCanvas
from .cloud_view import read_cloud,companion
from .backend.factory_rviz_state import load_local_map,atomic_json
from .backend.factory_console_model import validate_map_point,route_document,validate_name
from .backend.console_cloud import decode_cloud
from .video import VisionPanel
from .battery import BatteryLink
from .widgets import ClickComboBox,ClickDoubleSpinBox
from .backend.console_readiness import initial_blocker,navigation_blocker
from .map_workflow import STORE, completed_map_yaml
from .mapping_process import FactoryMappingProcess
from .map_upload import upload_missing
from .map_trash import move_to_trash
from .manual import ManualPanel


STYLE='''
QWidget { background:#0c1016; color:#e4ecf5; font-size:13px; }
QFrame#top { background:#171d27; border-bottom:1px solid #2b3442; }
QFrame#rail { background:#11161e; border-right:1px solid #262d37; }
QFrame#panel, QWidget#controls, QWidget#actions { background:#191f29; }
QFrame#panel { border:1px solid #2d3542; border-radius:7px; }
QStackedWidget, QStackedWidget > QWidget, PoseFields, ManualPanel, VideoTile { background:transparent; }
QWidget#actions {border-top:2px solid #394658; background:#1d2531;}
QLabel { background:transparent; }
QLabel#muted { color:#b1bece; font-size:12px; }
QLabel#title { color:#f3f8fc; font-size:19px; font-weight:700; }
QLabel#section { color:#ecf5ff; font-size:15px; font-weight:600; }
QLabel#badge { color:#cad5e3; background:#252f3e; border-radius:5px; padding:6px 12px; }
QLabel#demo { background:#32291a; color:#ffd083; padding:5px 16px; }
QLabel#footer { background:#171d27; color:#adbbcd; padding-left:12px; font-size:12px; }
QWidget#sideForm { background:transparent; }
QFrame#sidebar { background:#191f29; border-left:1px solid #303c4c; }
QWidget#connection { background:#1d2531; border-bottom:1px solid #344254; }
QPushButton#detail { background:transparent; color:#95caff; border:0; padding:4px 5px; font-size:12px; }
QPushButton#detail:hover,QPushButton#detail:checked { background:#213a56; color:#d8ebff; }
QPushButton#detail:focus { border:1px solid #74baff; }
QFrame#rule { background:#344152; }
QLabel#notice { color:#c5d6e4; font-size:12px; }
QPushButton { background:#2b3544; border:1px solid #414f62; border-radius:5px; padding:6px 9px; }
QSplitter QPushButton { padding:6px 4px; font-size:12px; }
QSplitter QComboBox { padding:5px 21px 5px 5px; font-size:12px; }
QSplitter QComboBox::drop-down { width:19px; }
QPushButton:hover { background:#394b62; border-color:#7297c7; }
QPushButton:focus { border-color:#9bcaff; }
QPushButton:checked { background:#193e6e; color:#d9edff; border-color:#549fff; font-weight:600; }
QPushButton:disabled { color:#91a0b4; background:#202833; border-color:#2e3743; }
QPushButton#primary { background:#63afff; color:#061a33; border-color:#63afff; font-weight:700; }
QPushButton#disconnect { color:#d4dfea; background:#293441; border-color:#46576a; }
QPushButton#disconnect:hover { color:#ffb3ae; border-color:#f07873; }
QPushButton#primary:hover { background:#91caff; }
QPushButton#primary:disabled { background:#273343; color:#9cafc6; border-color:#34465c; }
QPushButton#deleteMap { background:transparent; border:1px solid #624149; color:#ffa6a3; padding:5px 9px; }
QPushButton#deleteMap:hover { background:#50262e; border-color:#cd606b; color:#ffcfcb; }
QPushButton#deleteMap:disabled { color:#818999; border-color:#343e4c; }
QPushButton#danger { background:#50262e; color:#ffb3ae; border-color:#cd606b; }
QPushButton#danger:hover { background:#8d3540; color:white; }
QPushButton#danger:disabled { background:#252832; color:#ab9fa9; border-color:#383640; }
QPushButton:pressed:enabled { border-color:white; }
QPushButton#railItem { border:0; background:transparent; color:#afbfd2; padding:5px 0; font-size:12px; }
QPushButton#railItem:hover { background:#243143; }
QPushButton#railItem:checked { background:#183963; color:#ddecff; border-left:3px solid #63afff; }
QLineEdit,QComboBox,QDoubleSpinBox { background:#10161f; border:1px solid #424f62; border-radius:5px; padding:6px; selection-background-color:#1d5793; }
QLineEdit:focus,QDoubleSpinBox:focus,QComboBox:focus { border-color:#69b2ff; }
QComboBox { padding-right:30px; }
QComboBox::drop-down { subcontrol-origin:padding; subcontrol-position:top right; width:25px; border-left:1px solid #465368; background:#2b3748; border-top-right-radius:4px; border-bottom-right-radius:4px; }
QComboBox::down-arrow { image:url("__ASSETS__/arrow_down.svg"); width:12px; height:8px; }
QComboBox QAbstractItemView { background:#1d2531; color:#dbe5ec; selection-background-color:#1d5793; }
QDoubleSpinBox { padding-right:25px; }
QDoubleSpinBox::up-button { subcontrol-origin:border; subcontrol-position:top right; width:22px; height:16px; background:#2b3748; border-left:1px solid #465368; border-bottom:1px solid #465368; border-top-right-radius:4px; }
QDoubleSpinBox::down-button { subcontrol-origin:border; subcontrol-position:bottom right; width:22px; height:16px; background:#2b3748; border-left:1px solid #465368; border-bottom-right-radius:4px; }
QDoubleSpinBox::up-arrow { image:url("__ASSETS__/arrow_up.svg"); width:10px; height:7px; }
QDoubleSpinBox::down-arrow { image:url("__ASSETS__/arrow_down.svg"); width:10px; height:7px; }
QComboBox::drop-down:hover,QDoubleSpinBox::up-button:hover,QDoubleSpinBox::down-button:hover { background:#395779; }
QCheckBox { spacing:7px; background:transparent; }
QCheckBox::indicator { width:16px; height:16px; border:2px solid #9daec1; border-radius:3px; background:#10161f; }
QCheckBox::indicator:checked { image:url("__ASSETS__/check.svg"); background:#70baff; border-color:#b4d9ff; }
QCheckBox::indicator:hover { border-color:#d8eeff; }
QCheckBox::indicator:disabled { border-color:#4d5b6b; background:#242c37; }
QCheckBox#operatorConfirmation { padding:6px 5px; border:1px solid #465368; border-radius:6px; background:#222e3f; spacing:9px; }
QCheckBox#operatorConfirmation:checked { border-color:#70baff; }
QTableWidget { background:#141b25; alternate-background-color:#1d2531; border:1px solid #384559; gridline-color:#2e3848; }
QHeaderView::section { background:#273446; border:0; color:#c4d5eb; padding:6px; }
QTableWidget::item:selected { background:#225182; }
QScrollArea { border:0; background:#191f29; }
QScrollBar:vertical { background:#161e28; width:7px; }
QScrollBar::handle:vertical { background:#50647d; border-radius:3px; min-height:24px; }
QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical { height:0; }
QPlainTextEdit { background:#11171f; border:0; border-radius:4px; padding:3px; color:#b4c3d5; font-size:12px; }
QToolTip { background:#263348; color:white; border:1px solid #688fbd; }
'''.replace('__ASSETS__',(Path(__file__).resolve().parent/'assets').as_posix())


ASSETS=Path(__file__).resolve().parent/'assets'


def section(text,icon):
    heading=label(text,'section')
    heading.setStyleSheet('padding-left:25px; background:transparent url("'+
                           str(ASSETS/(icon+'.svg'))+'") no-repeat left center;')
    heading.setMinimumHeight(24)
    return heading


def rail_item(text,icon,activate):
    item=button('',activate)
    item.setObjectName('railItem')
    item.setAccessibleName(text)
    item.setCheckable(True)
    item.setFixedHeight(74)
    column=QVBoxLayout(item)
    column.setSpacing(4)
    symbol=QLabel()
    symbol.setPixmap(QIcon(str(ASSETS/(icon+'.svg'))).pixmap(25,25))
    for child in (symbol,QLabel(text)):
        child.setAttribute(Qt.WA_TransparentForMouseEvents)
        child.setAlignment(Qt.AlignCenter)
        column.addWidget(child)
    return item


class Signals(QObject):
    progress=pyqtSignal(str,str)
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
            spin=ClickDoubleSpinBox();spin.setRange(-99999,99999);spin.setDecimals(2);spin.setSingleStep(.1)
            spin.setMinimumWidth(72);column.addWidget(spin);row.addLayout(column);self.fields.append(spin)
        self.fields[2].setRange(-180,180);self.fields[2].setSingleStep(5)
    def value(self):
        x,y,a=[s.value() for s in self.fields];return dict(x=x,y=y,yaw=math.radians(a))
    def set_value(self,point):
        for field,value in zip(self.fields,[point['x'],point['y'],math.degrees(point['yaw'])]):field.setValue(value)


class ConsoleWindow(QMainWindow):
    def __init__(self,demo=False):
        super().__init__();self.demo=demo;self.setWindowTitle('Lite3 · 巡检控制台');self.resize(1460,960)
        self.setMinimumSize(1120,800);self.setStyleSheet(STYLE)
        self.link=DemoLink(self) if demo else SSHLink(self)
        self.session=ConsoleSession(self.link.send)
        self.battery=BatteryLink(self);self.battery.updated.connect(self.refresh)
        self.link.packet.connect(self.packet);self.link.lost.connect(self.disconnected)
        self.map_entries=[];self.route=[];self.last_cloud={};self.mode='single';self.map_serial=0
        self.hidden_maps=set()
        self.hash_busy=False;self.verify_id=None
        self.uploading=False
        self.repair_allowed=False
        self.mapping_job=None
        self.mapping_process=FactoryMappingProcess(self)
        self.mapping_process.progress.connect(self.map_progress)
        self.mapping_process.completed.connect(self.mapping_completed)
        self.mapping_process.failed.connect(lambda error:self.map_progress('FAILED',error))
        self.map_stage='IDLE'
        self.cloud_ticket=0
        self.completed_cloud=None
        self.navigation_health=None

        self.build()
        self.load_maps()
        QTimer.singleShot(0,self.canvas.fit_map)
        self.refresh()
        self.timer=QTimer(self);self.timer.setInterval(250);self.timer.timeout.connect(self.refresh);self.timer.start()
        if not demo:
            self.map_library_timer=QTimer(self)
            self.map_library_timer.timeout.connect(self.refresh_completed_maps)
            self.map_library_timer.start(2000)
        if demo:QTimer.singleShot(100,self.connect_robot)

    def build(self):
        shell=QWidget();self.setCentralWidget(shell);layout=QVBoxLayout(shell);layout.setContentsMargins(0,0,0,0);layout.setSpacing(0)
        top=QFrame();top.setObjectName('top');h=QHBoxLayout(top);h.setContentsMargins(18,9,18,9);h.setSpacing(14)
        mark=QLabel()
        mark.setPixmap(QIcon(str(ASSETS/'lite3-console.svg')).pixmap(38,38))
        h.addWidget(mark)
        h.addWidget(label('Lite3  巡检控制台','title'))
        h.addStretch()
        self.nav_status=label('原厂状态待连接','badge');h.addWidget(self.nav_status)
        self.ndt_status=label('NDT 待连接','badge');h.addWidget(self.ndt_status)
        self.ndt_status.setVisible(not self.demo)
        self.connection_status=label('●  未连接');h.addWidget(self.connection_status);layout.addWidget(top)
        self.battery_status=label('电量 —','badge');self.battery_status.setMinimumWidth(90);self.battery_status.setToolTip('等待真实电量数据；不根据电压估算百分比');h.addWidget(self.battery_status)
        self.battery_hint=label('','muted');h.addWidget(self.battery_hint)
        if self.demo:layout.addWidget(label('离线演示  ·  地图为恢复文件，点云和机器人标记为演示数据。全部机器人操作已禁用。','demo'))
        body=QHBoxLayout();body.setContentsMargins(0,0,0,0);body.setSpacing(0);layout.addLayout(body,1)
        rail=QFrame();rail.setObjectName('rail');rail.setFixedWidth(86);r=QVBoxLayout(rail);r.setContentsMargins(7,14,7,16);r.setSpacing(12)
        self.nav_tab=rail_item('导航任务','route',lambda:self.page('navigation'));self.nav_tab.setChecked(True);r.addWidget(self.nav_tab)
        self.mapping_tab=rail_item('建图观测','scan',lambda:self.page('mapping'));r.addWidget(self.mapping_tab)
        r.addStretch();r.addWidget(label('原厂系统\nNDT / Nav2'),0,Qt.AlignHCenter);body.addWidget(rail)
        center=QWidget();c=QVBoxLayout(center);c.setContentsMargins(14,14,14,8);c.setSpacing(10);body.addWidget(center,1)
        flow=QFrame();flow.setObjectName('flow');fl=QHBoxLayout(flow);fl.setContentsMargins(0,0,0,0);fl.setSpacing(4)
        self.steps=[]
        for _ in range(4):
            w=label('','step');w.setAlignment(Qt.AlignCenter)
            fl.addWidget(w,1);self.steps.append(w)
        c.addWidget(flow)
        self.map_panel=QFrame();self.map_panel.setObjectName('panel')
        map_layout=QVBoxLayout(self.map_panel);map_layout.setContentsMargins(10,8,10,8);map_layout.setSpacing(6)
        self.view_title=section('导航地图','map');map_layout.addWidget(self.view_title)
        tools=QHBoxLayout();tools.setSpacing(5)
        self.edit_buttons=[]
        for text,mode in [('平移','pan'),('初始位姿','initial'),('目标点','goal'),('巡航点','route')]:
            b=button(text,lambda checked=False,m=mode:self.edit_mode(m));b.setCheckable(True);b.setChecked(mode=='pan');tools.addWidget(b);self.edit_buttons.append((mode,b))
        map_layout.addLayout(tools)
        self.orbit_bar=QWidget()
        orbit=QHBoxLayout(self.orbit_bar)
        orbit.setContentsMargins(0,0,0,0)
        orbit.setSpacing(4)
        self.views=ClickComboBox()
        self.views.addItems(['立体','俯视','正视','侧视'])
        self.views.setToolTip('切换相机方向并适应视图')
        self.views.activated[str].connect(lambda name:self.canvas.preset(name))
        orbit.addWidget(self.views)
        self.open_cloud=button('打开 PCD',self.choose_cloud)
        self.open_cloud.setToolTip('只读查看本地 PCD，不切换导航地图')
        orbit.addWidget(self.open_cloud)
        self.return_cloud=button('返回',self.default_cloud)
        self.return_cloud.hide()
        orbit.addWidget(self.return_cloud)
        self.expand_cloud=button('放大视窗',self.expand_view)
        self.expand_cloud.setCheckable(True)
        orbit.addWidget(self.expand_cloud)
        self.orbit_bar.hide()
        map_layout.addWidget(self.orbit_bar)
        self.canvas=MapCanvas();self.canvas.pointPicked.connect(self.picked);self.canvas.cursorMoved.connect(self.cursor)
        self.canvas.setMinimumSize(282,120);map_layout.addWidget(self.canvas,1)
        self.video=VisionPanel(lambda:self.robot.text().strip(),lambda:self.key.text().strip(),demo=self.demo)
        bar=QHBoxLayout();self.coordinate=label('X —    Y —');self.coordinate.setWordWrap(True)
        bar.setSpacing(5);bar.addWidget(self.coordinate,1)
        self.cloud_toggle=QCheckBox('实时点云');self.cloud_toggle.setChecked(True);self.cloud_toggle.toggled.connect(self.show_cloud);bar.addWidget(self.cloud_toggle)
        self.cut_label=label('Z 上限')
        self.cut=QSlider(Qt.Horizontal)
        self.cut.setRange(1,100)
        self.cut.setValue(100)
        self.cut.setMinimumWidth(40)
        self.cut.setToolTip('向左拖动可隐藏顶部点云，最右侧显示全部高度。仅影响预览。')
        self.cut.valueChanged.connect(self.slice_changed)
        self.cut.sliderPressed.connect(lambda:setattr(self.canvas,'slicing',True))
        self.cut.sliderReleased.connect(self.end_slice)
        self.canvas.resetView.connect(lambda:self.views.setCurrentIndex(0))
        self.cut_label.hide();self.cut.hide()
        bar.addWidget(self.cut_label);bar.addWidget(self.cut,1)
        self.tilt=button('3D 视图',self.toggle_3d);self.tilt.setCheckable(True);bar.addWidget(self.tilt)
        bar.addWidget(button('适应视图',lambda:self.canvas.fit_map()));map_layout.addLayout(bar)
        self.scene_splitter=QSplitter(Qt.Horizontal);self.scene_splitter.setChildrenCollapsible(False);self.scene_splitter.setHandleWidth(10)
        self.scene_splitter.addWidget(self.map_panel);self.scene_splitter.addWidget(self.video)
        self.scene_splitter.setStretchFactor(0,1);self.scene_splitter.setStretchFactor(1,1)
        self.scene_splitter.setSizes([500,500]);c.addWidget(self.scene_splitter,1)
        self.scene_splitter.splitterMoved.connect(lambda *_:self.balance_views())
        QTimer.singleShot(0,self.balance_views)
        self.notice=label('选择地图后连接机器狗；复用已运行的原厂雷达与导航。');self.notice.setObjectName('notice');self.notice.setWordWrap(True)
        logs=QHBoxLayout();logs.addWidget(section('运行日志','log'));logs.addSpacing(10)
        logs.addWidget(self.notice,1);c.addLayout(logs)
        self.activity=QPlainTextEdit();self.activity.setReadOnly(True);self.activity.setMaximumHeight(74);self.activity.setMaximumBlockCount(100);c.addWidget(self.activity)
        panel=QFrame();panel.setObjectName('sidebar');panel.setFixedWidth(365)
        outer=QVBoxLayout(panel);outer.setContentsMargins(0,0,0,0);outer.setSpacing(0)

        # Device and session controls stay visible on both pages.
        connection=QWidget();connection.setObjectName('connection')
        device=QVBoxLayout(connection);device.setContentsMargins(12,10,12,10);device.setSpacing(6)
        row=QHBoxLayout();row.setSpacing(5)
        self.robot=QLineEdit('ysc@10.119.1.171')
        self.robot.setPlaceholderText('用户名@Jetson地址')
        self.robot.setAccessibleName('机器狗地址')
        self.connect_button=button('连接机器狗',self.connect_robot,primary=True)
        self.auth_toggle=button('连接设置');self.auth_toggle.setObjectName('detail')
        self.auth_toggle.setCheckable(True);self.auth_toggle.setToolTip('展开或收起 SSH 私钥路径，留空使用已有认证')
        row.addWidget(self.robot,1);row.addWidget(self.auth_toggle);row.addWidget(self.connect_button)
        device.addLayout(row)
        self.key=QLineEdit();self.key.setPlaceholderText('私钥路径（留空使用已有认证）')
        self.key.hide();self.auth_toggle.toggled.connect(self.key.setVisible)
        device.addWidget(self.key);outer.addWidget(connection)

        self.sidebar_scroll=QScrollArea();self.sidebar_scroll.setWidgetResizable(True)
        contents=QWidget();contents.setObjectName('controls')
        p=QVBoxLayout(contents);p.setContentsMargins(13,6,13,4);p.setSpacing(0)
        self.nav_form=QWidget();self.nav_form.setObjectName('sideForm')
        v=QVBoxLayout(self.nav_form);v.setContentsMargins(0,0,0,0);v.setSpacing(5)
        head=QHBoxLayout();head.addWidget(section('导航地图','map'));head.addStretch()
        self.rviz_button=button('本机 RViz',self.open_local_rviz)
        for item in (button('添加地图',self.add_map),self.rviz_button):
            item.setObjectName('detail');head.addWidget(item)
        self.setup_toggle=button('收起设置');self.setup_toggle.setObjectName('detail')
        self.setup_toggle.setCheckable(True);head.addWidget(self.setup_toggle);v.addLayout(head)
        self.map_combo=ClickComboBox();self.map_combo.currentIndexChanged.connect(self.map_changed)
        self.map_combo.setAccessibleName('选择导航地图')
        self.map_combo.setStyleSheet('QComboBox { font-size:12px; padding-right:26px; }')
        self.map_combo.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.delete_map_button=button('删除地图',lambda:self.guarded(self.delete_map))
        self.delete_map_button.setObjectName('deleteMap')
        picker=QHBoxLayout();picker.setSpacing(8)
        picker.addWidget(self.map_combo,1);picker.addWidget(self.delete_map_button)
        v.addLayout(picker)
        self.map_state=label('本地地图未核验');self.map_state.setWordWrap(True);v.addWidget(self.map_state)

        setup=QWidget();setup.setObjectName('sideForm')
        form=QVBoxLayout(setup);form.setContentsMargins(0,0,0,0);form.setSpacing(4)
        maprow=QHBoxLayout()
        self.verify_button=button('核验机载三件套',self.verify_map)
        self.prepare_button=button('加载所选地图',self.prepare_navigation)
        maprow.addWidget(self.verify_button);maprow.addWidget(self.prepare_button);form.addLayout(maprow)
        self.auto_fill=QCheckBox('核验时自动上传缺失文件')
        self.auto_fill.setToolTip('只补齐所选地图缺失的 PCD、PGM、YAML，不覆盖已有文件')
        self.map_settings=QSettings('Lite3','Console')
        self.auto_fill.setChecked(self.map_settings.value('maps/autoFill',True,type=bool))
        self.auto_fill.toggled.connect(lambda checked:self.map_settings.setValue('maps/autoFill',checked))
        form.addWidget(self.auto_fill)
        form.addWidget(section('初始位姿','target'))
        self.initial_fields=PoseFields();form.addWidget(self.initial_fields)
        self.initial_button=button('设置初始位姿',self.set_initial);form.addWidget(self.initial_button)
        v.addWidget(setup)
        self.pose_state=label('尚未设置初始位姿');self.pose_state.setWordWrap(True);v.addWidget(self.pose_state)
        self.setup_toggle.toggled.connect(setup.setHidden)
        self.setup_toggle.toggled.connect(lambda folded:self.setup_toggle.setText('展开定位设置' if folded else '收起设置'))
        self.map_combo.currentIndexChanged.connect(lambda *_:self.setup_toggle.setChecked(False))

        rule=QFrame();rule.setObjectName('rule');rule.setFixedHeight(1)
        v.addSpacing(2);v.addWidget(rule);v.addSpacing(2)
        modes=QHBoxLayout();modes.setSpacing(5)
        self.single_button=button('单点导航',lambda:self.task_mode('single'));self.single_button.setCheckable(True);self.single_button.setChecked(True)
        self.multi_button=button('多点巡航',lambda:self.task_mode('multi'));self.multi_button.setCheckable(True)
        modes.addWidget(self.single_button);modes.addWidget(self.multi_button);v.addLayout(modes)
        self.tasks=QStackedWidget();self.tasks.setFixedHeight(75);v.addWidget(self.tasks);v.addStretch(1)
        single=QWidget();sv=QVBoxLayout(single);sv.setContentsMargins(0,0,0,0)
        self.goal_fields=PoseFields();sv.addWidget(self.goal_fields);sv.addWidget(label('地图点选只编辑目标；点击执行才发送。'));self.tasks.addWidget(single)
        multi=QWidget();mv=QVBoxLayout(multi);mv.setContentsMargins(0,0,0,0);mv.setSpacing(6)
        self.route_combo=ClickComboBox();self.route_combo.currentIndexChanged.connect(self.choose_route);mv.addWidget(self.route_combo)
        self.route_table=QTableWidget(0,4);self.route_table.setHorizontalHeaderLabels(['点','X / m','Y / m','角度'])
        self.route_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch);self.route_table.verticalHeader().hide()
        self.route_table.setSelectionBehavior(QAbstractItemView.SelectRows);self.route_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.route_table.setMaximumHeight(155);self.route_table.setMinimumHeight(95);mv.addWidget(self.route_table)
        edits=QHBoxLayout();edits.setSpacing(4)
        for title,fn in [('上移',lambda:self.move_route(-1)),('下移',lambda:self.move_route(1)),('删除',self.remove_route),('保存',self.save_route)]:edits.addWidget(button(title,fn))
        mv.addLayout(edits);mv.addWidget(label('虚线仅表示点位顺序；路径由原厂规划。'));self.tasks.addWidget(multi)
        p.addWidget(self.nav_form)
        self.action_panel=QWidget();self.action_panel.setObjectName('actions');actions=QVBoxLayout(self.action_panel);actions.setContentsMargins(14,8,14,8);actions.setSpacing(5)
        self.operator=QCheckBox('定位、净空及原厂自主模式已确认');self.operator.setObjectName('operatorConfirmation');self.operator.setAccessibleName('现场导航确认');self.operator.setToolTip('请现场确认后手动勾选；不会自动勾选或发送目标');actions.addWidget(self.operator)
        self.execute_button=button('执行单点导航',self.execute,primary=True);actions.addWidget(self.execute_button)
        controls=QHBoxLayout();self.cancel_goal=button('取消当前点',self.cancel,danger=True);self.cancel_route=button('取消多点巡航',self.cancel,danger=True)
        controls.addWidget(self.cancel_goal);controls.addWidget(self.cancel_route);actions.addLayout(controls)
        lifecycle=QHBoxLayout()
        self.home_button=button('返回初始点',self.return_home)
        self.stop_button=button('结束当前导航进程',self.finish_navigation)
        lifecycle.addWidget(self.home_button,1);lifecycle.addWidget(self.stop_button,1)
        actions.addLayout(lifecycle)
        self.manual=ManualPanel(self.session,self.demo,self.action_panel);actions.addWidget(self.manual)
        self.mapping_form=QWidget();self.mapping_form.setObjectName('sideForm');self.mapping_form.hide()
        ml=QVBoxLayout(self.mapping_form);ml.setContentsMargins(0,0,0,0);ml.setSpacing(10)
        ml.addWidget(section('原厂一键建图','map'))
        self.mapping_name=QLineEdit('indoor_'+time.strftime('%Y%m%d_%H%M%S'))
        self.mapping_name.setAccessibleName('新地图名称');self.mapping_name.setPlaceholderText('输入新地图名称')
        ml.addWidget(self.mapping_name)
        self.mapping_driver=label('雷达驱动状态待连接');self.mapping_driver.setWordWrap(True)
        ml.addWidget(self.mapping_driver)
        self.mapping_confirm=QCheckBox('机器狗已静止，导航已结束，现场遥控')
        self.mapping_confirm.setToolTip('点击开始后保持静止，直到界面提示可以遥控扫图')
        self.mapping_confirm.setObjectName('operatorConfirmation');ml.addWidget(self.mapping_confirm)
        self.mapping_rtk=QCheckBox('室外 RTK 辅助建图（仅室外）')
        self.mapping_rtk.setToolTip('仅限室外使用：同步记录 Faster-LIO 轨迹与 GNSS/RTK，建图后生成地图地理参考，供 RTK 自动初始定位辅助 NDT')
        self.mapping_rtk.toggled.connect(self.rtk_toggled);ml.addWidget(self.mapping_rtk)
        self.mapping_rtk_confirm=QCheckBox('已确认在室外开阔环境，RTK 当前为 Fixed 固定解')
        self.mapping_rtk_confirm.setToolTip('RTK 建图仅限室外使用；开始建图前需等待 RTK 固定解并确认室外环境')
        self.mapping_rtk_confirm.setObjectName('operatorConfirmation')
        self.mapping_rtk_confirm.setEnabled(False)
        self.mapping_rtk_confirm.toggled.connect(lambda _=None:self.refresh());ml.addWidget(self.mapping_rtk_confirm)
        self.mapping_rtk_status=label('RTK 辅助建图未启用（仅原厂建图）')
        self.mapping_rtk_status.setWordWrap(True);ml.addWidget(self.mapping_rtk_status)
        self.mapping_start=button('开始原厂建图',self.start_mapping,primary=True)
        self.mapping_stop=button('结束建图并生成地图',self.stop_mapping)
        ml.addWidget(self.mapping_start);ml.addWidget(self.mapping_stop)
        self.mapping_progress=label('原厂建图 · 本机转换和回读 · 同步已校验地图')
        self.mapping_progress.setWordWrap(True);ml.addWidget(self.mapping_progress)
        self.grid_preview=QLabel()
        self.grid_preview.setAlignment(Qt.AlignCenter)
        self.grid_preview.hide()
        ml.addWidget(self.grid_preview)
        self.mapping_details=QPlainTextEdit()
        self.mapping_details.setReadOnly(True)
        self.mapping_details.setFixedHeight(115)
        self.mapping_details.setMaximumBlockCount(80)
        self.mapping_details.hide()
        ml.addWidget(self.mapping_details)
        self.mapping_logs=button('查看本批次日志',self.open_batch)
        ml.addWidget(self.mapping_logs)
        self.mapping_retry=button('继续上次批次',self.resume_mapping)
        ml.addWidget(self.mapping_retry)
        ml.addSpacing(10)
        ml.addWidget(section('点云与轨迹','scan'))
        self.mapping_state=label('等待 /cloud_registered');self.mapping_state.setWordWrap(True)
        ml.addWidget(self.mapping_state)
        self.mapping_trace_toggle=QCheckBox('显示建图轨迹与当前位置');self.mapping_trace_toggle.setChecked(True)
        self.mapping_trace_toggle.toggled.connect(self.show_mapping_trace);ml.addWidget(self.mapping_trace_toggle)
        ml.addWidget(button('清空点云显示历史',self.clear_cloud_history))
        info=label('3D 下左键旋转、右键平移，滚轮缩放。Z 上限仅裁切显示。')
        info.setWordWrap(True);ml.addWidget(info)
        p.addWidget(self.mapping_form);p.addStretch()
        self.sidebar_scroll.setWidget(contents)
        self.sidebar_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        outer.addWidget(self.sidebar_scroll,1);outer.addWidget(self.action_panel);body.addWidget(panel)
        self.footer=label('  离线编辑可用  ·  不自动连接，不启动原厂进程，不重放任务');self.footer.setObjectName('footer');self.footer.setMinimumHeight(26);layout.addWidget(self.footer)
        if not self.demo:QTimer.singleShot(500,self.video.connect_streams)
        if not self.demo:QTimer.singleShot(500,self.connect_battery)

    def connect_battery(self):
        if not self.demo and self.isVisible():self.battery.start(self.robot.text().strip(),self.key.text().strip())

    def balance_views(self):
        # Wide windows use two columns; small windows keep two equally sized rows.
        needed=2*max(self.video.minimumSizeHint().width(),self.map_panel.minimumSizeHint().width())+self.scene_splitter.handleWidth()
        orientation=Qt.Horizontal if self.scene_splitter.width()>=needed else Qt.Vertical
        compact=self.scene_splitter.width()<880
        changed=(self.scene_splitter.orientation()!=orientation or
                 compact!=getattr(self,'_compact_views',compact))
        self._compact_views=compact
        self.scene_splitter.setOrientation(orientation)
        available=(self.scene_splitter.width() if orientation==Qt.Horizontal else self.scene_splitter.height())-self.scene_splitter.handleWidth()
        self.scene_splitter.setSizes([max(1,available//2),max(1,available-available//2)])
        if changed:QTimer.singleShot(0,self.canvas.fit_map)

    def resizeEvent(self,event):
        super().resizeEvent(event)
        if hasattr(self,'scene_splitter'):self.balance_views()

    def guarded(self,fn):
        try:return fn()
        except Exception as error:self.log(str(error));self.notice.setText(str(error));return None

    def work(self,fn,done):
        task=Work(fn);task.signals.result.connect(done);task.signals.error.connect(lambda e:self.log(e));QThreadPool.globalInstance().start(task)

    def log(self,text):
        line=time.strftime('%Y-%m-%d %H:%M:%S')+'  '+str(text)
        self.activity.appendPlainText(line)
        try:
            if not getattr(self,'activity_log_path',None):
                directory=ROOT/'results/ui_sessions';directory.mkdir(parents=True,exist_ok=True,mode=0o700)
                self.activity_log_path=directory/(time.strftime('%Y%m%d_%H%M%S')+'_'+str(os.getpid())+'.log')
            fd=os.open(str(self.activity_log_path),os.O_WRONLY|os.O_CREAT|os.O_APPEND,0o600)
            with os.fdopen(fd,'a') as stream:stream.write(line+'\n')
        except OSError:pass

    def load_maps(self):
        self.map_combo.blockSignals(True)
        for path in sorted((ROOT/'maps/factory').glob('*.yaml')):
            if path.with_suffix('.pcd').is_file():self.map_entries.append(path);self.map_combo.addItem(path.stem)
        self.map_combo.blockSignals(False)
        if not self.demo:
            self.refresh_completed_maps()
        preferred=('lite3_20261215','lite3_indoor_20261208_095503')
        i=next((i for name in preferred for i,p in enumerate(self.map_entries) if p.stem==name),0)
        self.map_combo.setCurrentIndex(i)
        if self.session.selected is None and self.map_entries:self.map_changed(i)

    def refresh_completed_maps(self):
        try:
            batches=sorted(STORE.iterdir())
        except OSError:
            return
        shown={path.stem for path in self.map_entries}
        index=self.map_combo.currentIndex()
        with QSignalBlocker(self.map_combo):
            for batch in batches:
                if batch.name in shown or batch.name in self.hidden_maps:
                    continue
                path=completed_map_yaml(batch)
                if path is not None:
                    self.map_entries.append(path)
                    self.map_combo.addItem(path.stem)
            self.map_combo.setCurrentIndex(index)

    def map_changed(self,index):
        if not 0<=index<len(self.map_entries):return
        previous=self.session.selected
        def choose():
            path=self.map_entries[index];local=load_local_map(path)
            self.session.choose_map(path.stem,local);self.map_serial+=1;self.route=[]
            self.operator.setChecked(False)
            self.canvas.initial=None;self.canvas.target=None;self.canvas.pose=None;self.canvas.path=[];self.canvas.clouds.pop('navigation',None)
            self.canvas.set_map(local)
            if self.canvas.context=='navigation':
                self.reset_cloud()
                if self.canvas.tilted:self.default_cloud()
            self.refresh_route();self.load_routes()
            if self.demo:self.link.local_map=local
            self.log('所选地图：'+path.stem+'；未切换机载地图')
        self.guarded(choose)
        if previous and self.session.selected is previous:
            self.map_combo.blockSignals(True);self.map_combo.setCurrentText(previous[0]);self.map_combo.blockSignals(False)

    def deletion_blocker(self):
        session=self.session
        state=session.state
        if self.demo:return '演示模式不允许删除地图'
        if not session.selected or self.map_combo.currentIndex()<0:return '请先选择地图'
        if (self.uploading or session.busy or session.returning or session.uncertain or session.exit_unconfirmed
                or session.manual_requested or self.manual.phase!='disabled' or session.pending
                or self.hash_busy or self.verify_id or self.mapping_process.active
                or state.get('mapping',{}).get('active') or state.get('factory_runtime')
                or state.get('navigation_active') or (session.connected and
                (not session.fresh or not state.get('navigation_runtime',{}).get('idle')))):
            return '请先结束导航、建图或接管，等待地图操作完成'
        return ''

    def delete_map(self):
        reason=self.deletion_blocker()
        if reason:raise ValueError(reason)
        path=self.map_entries[self.map_combo.currentIndex()]
        selected=self.session.selected
        if path.resolve()!=Path(selected[1]['yaml']):
            raise ValueError('地图选择已改变，请重新选择')
        managed=path.parent==ROOT/'maps/factory' and path.suffix=='.yaml'
        title='删除本地地图' if managed else '从列表移除'
        dialog=QMessageBox(self)
        dialog.setWindowTitle(title)
        dialog.setTextFormat(Qt.PlainText)
        dialog.setText(title+'「'+path.stem+'」？')
        dialog.setInformativeText(('PCD、PGM 和 YAML 将移到 maps/trash，可手动恢复。'
            if managed else '仅从本次会话移除，外部文件保持不变。')+
            '\n机载地图和已保存的巡航路线将保留。')
        cancel=dialog.addButton('取消',QMessageBox.RejectRole)
        confirm=dialog.addButton('移入回收站' if managed else '确认移除',QMessageBox.DestructiveRole)
        confirm.setObjectName('danger')
        dialog.setDefaultButton(cancel);dialog.setEscapeButton(cancel)
        dialog.exec_()
        if dialog.clickedButton()!=confirm:return
        if self.deletion_blocker() or self.session.selected is not selected:
            raise ValueError('任务状态或地图已改变，已取消删除')
        folder=move_to_trash(path,ROOT/'maps') if managed else None
        if path==STORE/path.stem/'output'/path.name:
            self.hidden_maps.add(path.stem)
        self.map_combo.blockSignals(True)
        for i in reversed(range(len(self.map_entries))):
            if self.map_entries[i]==path:
                self.map_entries.pop(i);self.map_combo.removeItem(i)
        self.map_combo.setCurrentIndex(-1);self.map_combo.blockSignals(False)
        self.map_serial+=1
        self.session.selected=None;self.session.initial=None;self.session.initial_ready=False
        self.session.initial_sent_ns=None;self.session.initial_tf_sequence=None
        self.operator.setChecked(False)
        self.canvas.local_map=None;self.canvas.bitmap=None
        self.reset_cloud()
        self.canvas.initial=None;self.canvas.target=None;self.canvas.pose=None;self.canvas.path=[]
        self.canvas.clouds.pop('navigation',None)
        self.route=[];self.refresh_route();self.load_routes();self.canvas.update()
        self.refresh()
        message=('已移入回收站 · '+str(folder)) if managed else '已从列表移除 '+path.stem
        self.log(message);self.notice.setText(message)

    def add_map(self):
        if self.uploading or self.hash_busy or self.verify_id:return
        filename,_=QFileDialog.getOpenFileName(self,'选择本地地图 YAML',str(ROOT/'maps'),'地图 (*.yaml *.yml)')
        if filename:
            p=Path(filename);self.map_entries.append(p);self.map_combo.addItem(p.stem);self.map_combo.setCurrentIndex(len(self.map_entries)-1)

    def connect_robot(self):
        if self.session.connected:
            self.link.close();return
        self.connect_button.setEnabled(False);self.connect_button.setText('正在连接…')
        self.map_endpoint=(self.robot.text().strip(),self.key.text().strip())
        try:self.link.connect_robot(*self.map_endpoint)
        except Exception as error:self.disconnected(str(error))

    def disconnected(self,message):
        # The read-only battery channel is independent of the navigation SSH.
        self.session.disconnect();self.manual.forget('导航连接已断开；手动控制不会自动恢复')
        self.canvas.pose=None;self.canvas.path=[];self.canvas.clouds.clear();self.canvas.history=None
        self.canvas.mapping_trace=None
        self.operator.setChecked(False)
        self.hash_busy=False;self.verify_id=None
        self.connect_button.setEnabled(True);self.connect_button.setText('连接机器狗');self.log(message);self.refresh()

    def packet(self,message):
        repair=None
        if (self.verify_id and message.get('type')=='reply' and message.get('id')==self.verify_id
                and message.get('epoch')==self.session.epoch):
            request=self.session.pending.get(self.verify_id)
            self.verify_id=None
            if request and self.repair_allowed and message.get('missing') and not message.get('ok'):
                repair=(request[1],message['missing'])
            self.repair_allowed=False
        if message.get('type')=='hello':
            selected=self.session.selected;self.session.hello(message['epoch']);self.connect_button.setEnabled(True);self.connect_button.setText('断开连接')
            self.manual.forget()
            if selected:self.session.choose_map(*selected)
            if not self.demo:self.battery.start(self.robot.text().strip(),self.key.text().strip())
            self.log('适配器已连接；选择并核验地图后，点击加载所选地图')
        elif message.get('type')=='cloud' and message.get('epoch')==self.session.epoch:
            try:
                points=decode_cloud(message);self.canvas.cloud(message['kind'],points,message['frame']);self.last_cloud[message['kind']]=time.monotonic()
            except Exception as error:self.log('点云帧已丢弃：'+str(error))
        elif message.get('type')=='mapping_trace'  and message.get('epoch')==self.session.epoch:
            try:self.canvas.receive_mapping_trace(message)
            except Exception as error:self.log('建图轨迹已丢弃：'+str(error))
        else:self.session.receive(message)
        if repair:self.guarded(lambda:self.repair_map(*repair))
        self.manual.receive(message)
        self.refresh()

    def repair_map(self,request,missing):
        session=self.session
        if (self.demo or not session.fresh or not session.selected or session.selected[0]!=request['map_name']
                or self.uploading or self.mapping_process.active or self.deletion_blocker()):
            raise ValueError('请结束当前任务并在连接稳定后重新核验地图')
        name,local=session.selected
        endpoint=self.map_endpoint
        epoch,serial=session.epoch,self.map_serial
        self.uploading=True
        self.log('正在补齐机载地图 '+name+' · '+', '.join(missing))
        def finish(error=None):
            self.uploading=False
            if error:
                self.log(error);self.notice.setText(error)
            elif session.connected and epoch==session.epoch and serial==self.map_serial:
                self.log('已补齐机载文件，正在重新核验 '+name)
                self.verify_map(recheck=True)
            else:self.log('上传完成，请重新核验机载地图')
            self.refresh()
        task=Work(lambda:upload_missing(*endpoint,name,local,request['hashes'],missing))
        task.signals.result.connect(lambda _:finish())
        task.signals.error.connect(finish)
        QThreadPool.globalInstance().start(task)

    def verify_map(self,checked=False,recheck=False):
        if not self.session.selected:return
        if self.hash_busy or self.verify_id or self.uploading:return
        self.repair_allowed=self.auto_fill.isChecked() and not recheck and not self.demo
        self.hash_busy=True
        name,local=self.session.selected;serial=self.map_serial;self.log('正在核对本地与机载地图三件套…')
        def hash_local():
            pcd=companion(local['yaml'])
            if pcd is None:raise FileNotFoundError('缺少本地 PCD')
            paths={'yaml':Path(local['yaml']),'pgm':Path(local['image']),'pcd':pcd}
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
        self.reset_cloud()
        self.canvas.set_context(context);mapping=context=='mapping';self.nav_form.setVisible(not mapping)
        self.mapping_form.setVisible(mapping)
        self.sidebar_scroll.verticalScrollBar().setValue(0)
        self.action_panel.setVisible(not mapping)
        self.nav_tab.setChecked(not mapping);self.mapping_tab.setChecked(mapping);self.view_title.setText('原厂实时建图' if mapping else '导航地图')
        self.tilt.setChecked(self.canvas.tilted)
        self.toggle_3d()
        for mode,b in self.edit_buttons:b.setEnabled(not mapping)
        self.notice.setText('复用现场原厂 Faster-LIO；显示抽样不参与建图计算。' if mapping else '选择编辑工具，在地图按下并拖动确定位置和朝向。')

    def edit_mode(self,mode):
        if self.canvas.context=='mapping':return
        if mode in ('initial','goal','route'):
            self.setup_toggle.setChecked(mode!='initial')
            self.sidebar_scroll.verticalScrollBar().setValue(0)
        if self.canvas.tilted:
            self.tilt.setChecked(False)
            self.toggle_3d()
        self.canvas.mode=mode
        for m,b in self.edit_buttons:b.setChecked(m==mode)
        if mode=='route':self.task_mode('multi',False)
        elif mode=='goal':self.task_mode('single',False)
        self.canvas.update()

    def task_mode(self,mode,edit=True):
        self.mode=mode;self.tasks.setCurrentIndex(int(mode=='multi'));self.single_button.setChecked(mode=='single');self.multi_button.setChecked(mode=='multi')
        self.tasks.setFixedHeight(202 if mode=='multi' else 75)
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

    def mapping_blocker(self):
        session = self.session
        state = session.state
        if self.demo or not session.fresh:
            return '请先连接机器狗'
        if self.mapping_process.active or state.get('mapping_native') or state.get('mapping', {}).get('active'):
            return '已有原厂建图批次，请等待它结束'
        if (not state.get('navigation_runtime', {}).get('idle') or state.get('factory_runtime')
                or session.busy or session.returning or session.exit_unconfirmed or session.uncertain
                or any(op == 'prepare_navigation' for op, _ in session.pending.values())):
            return '请先正常结束当前导航或巡航'
        if session.manual_requested or self.manual.phase != 'disabled':
            return '请先退出人工接管'
        if self.uploading or self.hash_busy or self.verify_id:
            return '请等待当前地图操作完成'
        return ''

    def rtk_toggled(self, checked):
        self.mapping_rtk_confirm.setEnabled(bool(checked))
        if not checked:
            self.mapping_rtk_confirm.setChecked(False)
            self.mapping_rtk_status.setText('RTK 辅助建图未启用（仅原厂建图）')
        else:
            self.mapping_rtk_status.setText('RTK 辅助建图已选择（仅室外）：需 RTK Fixed 固定解；建图后生成地图地理参考')
        self.refresh()

    def start_mapping(self):
        if self.mapping_confirm.isChecked():
            self.guarded(lambda: self.launch_mapping(resume=False))

    def resume_mapping(self):
        self.guarded(lambda: self.launch_mapping(resume=True))

    def mapping_batch(self):
        name = self.mapping_name.text().strip()
        try:
            validate_name(name)
            root = STORE / name
            if root.is_symlink() or name == 'lite3':
                return None
            state = json.loads((root / 'manifest.json').read_text())
            if state.get('name') == name and state.get('ticket') and state.get('stage') != 'COMPLETED':
                return root
        except (OSError, ValueError, AttributeError):
            pass
        return None

    def launch_mapping(self, resume):
        reason = self.mapping_blocker()
        if reason:
            raise ValueError(reason)
        rtk = bool(self.mapping_rtk.isChecked())
        if rtk and not self.mapping_rtk_confirm.isChecked():
            raise ValueError('启用 RTK 辅助建图时必须确认在室外开阔环境且 RTK 当前为 Fixed 固定解')
        name = validate_name(self.mapping_name.text().strip())
        if name == 'lite3':
            raise ValueError('lite3 是原厂默认地图名，请使用新名称')
        if resume:
            if self.mapping_batch() is None:
                raise ValueError('找不到可以继续的批次')
        elif os.path.lexists(STORE / name) or any(
                os.path.lexists(ROOT / 'maps/factory' / (name + '.' + ext)) for ext in ('pcd','pgm','yaml')):
            raise ValueError('本机已有同名地图或建图批次')
        self.mapping_job = STORE / name
        self.mapping_details.clear()
        self.grid_preview.hide()
        if not resume:
            self.completed_cloud = None
            if self.canvas.context == 'mapping':
                self.reset_cloud()
            self.canvas.history = None
            self.canvas.mapping_trace = None
            self.canvas.clouds.pop('mapping', None)
        self.mapping_confirm.setChecked(False)
        if rtk:
            self.mapping_rtk_confirm.setChecked(False)
            self.mapping_rtk_status.setText('RTK 辅助建图已启动，等待 Jetson 检查 RTK 服务与固定解')
        else:
            self.mapping_rtk_status.setText('RTK 辅助建图未启用（仅原厂建图）')
        self.map_progress('CHECKING', '正在连接 Jetson，继续本次批次' if resume else '开始检查原厂建图环境')
        if rtk:
            self.mapping_process.start(name, *self.map_endpoint, resume=resume,
                                       rtk=True, rtk_outdoor=True)
        else:
            self.mapping_process.start(name, *self.map_endpoint, resume=resume)
        self.refresh()

    def stop_mapping(self):
        self.mapping_process.save()

    def open_batch(self):
        from PyQt5.QtCore import QUrl
        from PyQt5.QtGui import QDesktopServices
        folder = self.mapping_job or self.mapping_batch()
        if folder is not None and folder.is_dir():
            QDesktopServices.openUrl(QUrl.fromLocalFile(str(folder)))
        else:
            self.log('本机尚未生成批次目录')

    def map_progress(self, stage, detail):
        if stage == 'RTK_STATUS':
            self.mapping_rtk_status.setText(detail)
            return
        if stage in ('RTK_CHECKING', 'RTK_RECORDING', 'RTK_ANALYZING', 'RTK_GEOREF',
                     'RTK_WARNING', 'RTK_COMPLETED'):
            prefixes = {'RTK_CHECKING': 'RTK 检查中', 'RTK_RECORDING': 'RTK 记录中',
                        'RTK_ANALYZING': 'RTK 地理参考计算中', 'RTK_GEOREF': 'RTK 地理参考',
                        'RTK_WARNING': 'RTK 提示', 'RTK_COMPLETED': 'RTK 完成'}
            self.mapping_rtk_status.setText(prefixes.get(stage, stage) + ' · ' + detail)
            self.mapping_details.show()
            line = stage + ' · ' + detail
            self.mapping_details.appendPlainText(line)
            self.log(line)
            return
        self.map_stage = stage
        labels = {'CHECKING': '检查原厂建图环境', 'MAPPING': '正在启动原厂 Faster-LIO',
                  'READING_CAPTURE': '校验机载保存记录', 'PCD_SAVED': '机载 PCD 已保存',
                  'PCD_DOWNLOADING': '下载并核验 PCD', 'PCD_VERIFIED': 'PCD 已核验',
                  'VM_CONVERTING': '原厂 my_octomap 转换中', 'MAP_VALIDATING': 'Galactic map_server 回读中',
                  'MAP_VALIDATED': '逐格核验通过', 'JETSON_SYNCING': '同步机载地图三件套',
                  'COMPLETED': '地图已同步并加入下拉列表', 'FAILED': '建图流程中断 · 请查看详情'}
        self.mapping_progress.setText(labels.get(stage, detail))
        self.mapping_details.show()
        line = stage + ' · ' + detail
        self.mapping_details.appendPlainText(line)
        self.log(line)

    def mapping_completed(self, yaml_path):
        path = completed_map_yaml(self.mapping_job)
        if path is None or str(path) != yaml_path:
            self.map_progress('FAILED', '建图脚本的结果与本次批次不一致')
            return
        self.refresh_completed_maps()
        self.completed_cloud = companion(path)
        if self.canvas.context == 'mapping' and self.canvas.tilted and self.completed_cloud:
            self.load_cloud(self.completed_cloud)
        self.grid_preview.setPixmap(QPixmap(str(path.with_suffix('.pgm'))).scaled(270,170,Qt.KeepAspectRatio))
        self.grid_preview.show()
        self.map_progress('COMPLETED', str(path))
        try:
            manifest = self.mapping_job / 'manifest.json'
            state = json.loads(manifest.read_text()) if manifest.is_file() else {}
            rtk = state.get('rtk') or {}
            if rtk.get('enabled'):
                res = rtk.get('result') or {}
                if res.get('ok'):
                    self.mapping_rtk_status.setText(
                        'RTK 地理参考已生成 · %s · 已保存到机载 rtk_stage1/maps/%s' % (
                            res.get('status'), path.parent.name))
                elif res:
                    self.mapping_rtk_status.setText(
                        'RTK 地理参考未完成 · %s' % (res.get('error') or res.get('status') or '未知'))
        except (OSError, ValueError, AttributeError):
            pass
        self.refresh()

    def reset_cloud(self):
        self.cloud_ticket+=1
        self.canvas.clear_saved()
        self.view_title.setText('原厂实时建图' if self.canvas.context=='mapping' else '导航地图')
        self.return_cloud.hide()
        self.cut.setValue(100)

    def choose_cloud(self):
        start=STORE if STORE.exists() else ROOT/'maps'
        path,_=QFileDialog.getOpenFileName(self,'只读查看三维点云',str(start),'原厂二进制点云 (*.pcd)')
        if path:self.load_cloud(Path(path),True)

    def load_cloud(self,path,standalone=False):
        self.reset_cloud()
        ticket=self.cloud_ticket
        self.return_cloud.setVisible(standalone)
        self.canvas.loading='正在加载 '+path.name
        task=Work(lambda:read_cloud(path))
        def show(result):
            if ticket!=self.cloud_ticket:return
            xyz,total=result
            self.canvas.set_saved(path,xyz,total,standalone)
            self.view_title.setText('本地 PCD 预览 · 不切换导航地图' if standalone else '三维点云地图')
            self.log(f'三维预览 · {path.name} · {len(xyz):,} / {total:,} 点')
        def fail(reason):
            if ticket!=self.cloud_ticket:return
            self.canvas.loading='PCD 读取失败 · 查看运行日志'
            self.log('PCD 读取失败 '+str(reason))
            self.canvas.update()
        task.signals.result.connect(show)
        task.signals.error.connect(fail)
        QThreadPool.globalInstance().start(task)

    def default_cloud(self):
        self.reset_cloud()
        if self.canvas.context=='mapping':
            path=self.completed_cloud
        elif self.canvas.local_map:
            path=companion(self.canvas.local_map['yaml'])
        else:path=None
        if path:self.load_cloud(path)
        else:self.canvas.fit_map()

    def end_slice(self):
        self.canvas.slicing=False
        self.canvas.update()

    def slice_changed(self,value):
        self.canvas.upper=value
        self.cut_label.setText('Z 上限' if value==100 else f'Z {value}%')
        self.canvas.update()

    def expand_view(self,checked):
        self.video.setVisible(not checked)
        self.expand_cloud.setText('恢复分屏' if checked else '放大视窗')
        if not checked:self.balance_views()
        QTimer.singleShot(0,self.canvas.fit_map)

    def toggle_3d(self):
        enabled=self.tilt.isChecked()
        self.canvas.set_3d(enabled)
        self.orbit_bar.setVisible(enabled)
        self.cut_label.setVisible(enabled)
        self.cut.setVisible(enabled)
        self.coordinate.setVisible(not enabled)
        self.tilt.setText('返回 2D' if enabled else '3D 视图')
        for m,b in self.edit_buttons:
            b.setChecked(m=='pan')
            b.setVisible(not enabled)
        if enabled:
            self.views.setCurrentIndex(0)
            self.canvas.preset('立体')
            self.default_cloud()
        else:
            self.reset_cloud()
            if self.expand_cloud.isChecked():self.expand_cloud.click()
        QTimer.singleShot(0,self.canvas.fit_map)

    def show_cloud(self,value):self.canvas.show_cloud=value;self.canvas.update()
    def show_mapping_trace(self,value):self.canvas.show_mapping_trace=value;self.canvas.update()
    def clear_cloud_history(self):self.canvas.history=None;self.canvas.update()
    def cursor(self,x,y):self.coordinate.setText('X %.2f m    Y %.2f m'%(x,y))

    def refresh_navigation_status(self, state, live, mapping_busy):
        runtime = state.get('navigation_runtime', {})
        localization = state.get('localization', {})
        if not live:
            waiting = '等待状态更新' if self.session.connected else '待连接'
            process_text = '导航进程 · ' + waiting
            process_detail = process_text
            ndt_text = 'NDT · ' + waiting
            ndt_detail = ndt_text
            nav2_detail = ''
        else:
            if runtime.get('idle') is True:
                process_text = '导航进程未运行'
                process_detail = process_text
                ndt_text = 'NDT 等待导航进程'
            else:
                if state.get('factory_runtime'):
                    process_text = '导航进程已加载'
                    process_detail = process_text
                else:
                    process_text = '导航进程待核验'
                    process_detail = state.get('factory_runtime_reason') or process_text
                ndt_text = 'NDT 定位已确认' if localization.get('ready') else 'NDT 等待定位确认'
            ndt_detail = ndt_text if runtime.get('idle') is True else localization.get('reason') or ndt_text
            lifecycle = '已就绪' if state.get('navigation_active') else '等待就绪'
            action = '可用' if state.get('action_ready') else '不可用'
            nav2_detail = f'Nav2 生命周期{lifecycle}，NavigateToPose {action}'

        self.ndt_status.setText(ndt_text)
        self.ndt_status.setToolTip(ndt_detail)
        self.nav_status.setToolTip('\n'.join(filter(None, (process_detail, nav2_detail))))
        nav_text = process_text
        if self.demo:
            nav_text = '离线演示'
        elif self.session.returning and self.session.returning['mode'] == 'stop':
            nav_text = '正在结束导航'
        elif self.manual.phase != 'disabled':
            nav_text = '人工接管 · 低速键盘' if self.manual.phase == 'armed' else '正在切换人工接管'
        elif mapping_busy:
            nav_text = '原厂建图批次运行中'
        self.nav_status.setText(nav_text)

        if self.demo or not self.session.connected:
            self.navigation_health = None
        elif live or self.navigation_health is not None:
            health = (process_text, process_detail, ndt_detail, nav2_detail)
            if health != self.navigation_health:
                self.navigation_health = health
                self.log('；'.join(dict.fromkeys(filter(None, health))))

    def refresh(self):
        self.session.tick();s=self.session.state;fresh=self.session.fresh;live=fresh and not self.demo
        mapping_busy = bool(self.mapping_process.active or s.get('mapping_native')
                            or s.get('mapping', {}).get('active'))
        self.manual.setEnabled(not mapping_busy)
        sample=self.battery.snapshot()
        # One authority for the badge. ROS diagnostics never overwrite UDP SOC.
        percent=sample.get('battery_percent') if not self.demo else None
        battery_stale=percent is None
        if battery_stale and not self.demo:percent=sample.get('last_battery_percent')
        hint='' if self.demo or not battery_stale else ('待更新' if sample.get('connected') else '离线')
        value='电量 —' if percent is None else '电量 %.0f%%'%percent
        source=sample.get('source') or sample.get('reason','等待电量数据')
        if battery_stale and percent is not None:source='上次有效读数 · '+source
        if self.battery_status.text()!=value:self.battery_status.setText(value)
        if self.battery_hint.text()!=hint:self.battery_hint.setText(hint)
        if self.battery_status.toolTip()!=source:self.battery_status.setToolTip(source)
        color='#b3c0d1' if percent is None else '#ffc466' if percent<20 else '#73e8b6'
        battery_style='font-size:13px;font-weight:600;color:'+color
        if self.battery_status.styleSheet()!=battery_style:self.battery_status.setStyleSheet(battery_style)
        appearance='disconnect' if self.connect_button.text()=='断开连接' else 'primary'
        if self.connect_button.objectName()!=appearance:
            self.connect_button.setObjectName(appearance)
            self.connect_button.style().unpolish(self.connect_button)
            self.connect_button.style().polish(self.connect_button)
        connection_color='#ffd083' if self.demo else '#61e2ac' if fresh else '#ff948c'
        link_style='color:'+connection_color+';font-weight:600'
        if self.connection_status.styleSheet()!=link_style:self.connection_status.setStyleSheet(link_style)
        self.connection_status.setText('●  演示' if self.demo else '●  已连接' if fresh else '●  未连接 / 状态过期')
        localization=s.get('localization',{})
        nav2_ready=bool(s.get('navigation_active') and s.get('action_ready'))
        ready=nav2_ready and bool(localization.get('ready'))
        self.refresh_navigation_status(s,live,mapping_busy)
        if s.get('navigation_runtime',{}).get('idle'):self.operator.setChecked(False)
        d=self.session.selected[1]['descriptor'] if self.session.selected else None
        title='地图三件套一致 · 已加载匹配' if self.session.verified else '三件套已核验，等待原厂加载相同地图' if s.get('map_files_verified') else '地图三件套未核验'
        if self.demo:title='演示地图 · 未进行机载核验'
        self.map_state.setText(title if d else '请选择或添加地图')
        blocker=self.deletion_blocker()
        index=self.map_combo.currentIndex()
        external=index>=0 and self.map_entries[index].parent!=ROOT/'maps/factory'
        self.delete_map_button.setText('移除地图' if external else '删除地图')
        self.delete_map_button.setEnabled(not blocker)
        self.delete_map_button.setToolTip(blocker or ('仅从列表移除' if external else '移到本地回收站，保留机载地图'))
        self.map_combo.setToolTip((self.session.selected[0]+'\n%d × %d · %.2f m/格'%(d['width'],d['height'],d['resolution'])) if d else '')
        if self.session.initial is None:
            pose_text='尚未设置初始位姿 · 可在地图拖动箭头或输入坐标'
        elif not live:
            pose_text='初始点已保存 · 等待实时定位状态'
        elif not localization.get('ready'):
            pose_text='初始点已保存 · '+(localization.get('reason') or '等待 NDT 定位确认')
        elif not self.session.initial_ready or not s.get('pose'):
            pose_text='初始点已保存 · 等待初始位姿后的新定位 TF'
        else:
            pose_text='初始点已保存 · NDT 定位已确认'
        self.pose_state.setText(pose_text)
        self.canvas.pose=s.get('pose') if fresh else None;self.canvas.path=s.get('path',[]) if fresh else []
        self.canvas.initial=self.session.initial
        self.canvas.allow_nav_cloud=bool(self.demo or self.session.initial_ready)
        self.auto_fill.setEnabled(not self.uploading and not self.verify_id and not self.hash_busy)
        self.map_combo.setEnabled(not self.uploading and not self.session.manual_requested and not self.session.busy and not self.session.returning and not self.hash_busy and not self.verify_id)
        self.verify_button.setEnabled(not mapping_busy and not self.uploading and bool(d) and live and not self.session.busy and not self.hash_busy and not self.verify_id)
        self.verify_button.setText('正在补齐文件…' if self.uploading else '读取本地地图…' if self.hash_busy else '机载核验中…' if self.verify_id else '核验机载三件套')
        initial_reason=initial_blocker(s,self.session.verified,live,self.session.busy)
        if self.session.returning or self.session.exit_unconfirmed:initial_reason='请等待当前取消或导航退出得到确认'
        if self.session.manual_requested:initial_reason='请先退出人工接管'
        if mapping_busy:initial_reason='请等待当前建图批次结束'
        self.initial_button.setEnabled(not initial_reason)
        self.initial_button.setToolTip(initial_reason or '发布到原厂 /initialpose，然后等待 NDT 确认')
        self.prepare_button.setEnabled(not mapping_busy and not self.uploading and not self.hash_busy and not self.verify_id and bool(d) and s.get("selected_map")==self.session.selected[0] and live and not self.session.manual_requested and bool(s.get('map_files_verified')) and not self.session.busy and not self.session.returning and not self.session.exit_unconfirmed and not any(op=='prepare_navigation' for op,_ in self.session.pending.values()) and not s.get('mapping',{}).get('active'))
        self.prepare_button.setToolTip('核验后加载当前地图；复用原厂雷达和定位导航，不发送目标')
        self.rviz_button.setEnabled(bool(self.session.selected) and not self.demo)

        try:self.session.require_ready();can_run=live and not self.session.busy and not self.session.returning and not self.session.uncertain
        except ValueError:can_run=False
        execute_reason=navigation_blocker(s,self.session.verified,live,self.session.initial_ready,self.session.busy)
        if not execute_reason and self.session.uncertain:execute_reason='上次目标状态不确定，请先取消并确认'
        if self.session.exit_unconfirmed:execute_reason='导航退出尚未确认，请检查机载进程状态'
        if not execute_reason and self.session.returning:execute_reason='正在处理取消或返回初始点'
        if not execute_reason and not self.operator.isChecked():execute_reason='请先勾选定位、净空及原厂自主模式已确认'
        if not execute_reason and self.mode=='multi' and not self.route:execute_reason='请添加巡航点或选择已保存路线'
        if self.session.manual_requested:execute_reason='正在人工接管；退出后重新加载地图和初始位姿'
        if mapping_busy:execute_reason='请等待当前建图批次结束'
        self.execute_button.setEnabled(not execute_reason)
        self.execute_button.setToolTip(execute_reason or '向原厂 Nav2 发送一次目标请求')
        if self.canvas.context=='navigation':
            self.notice.setText(execute_reason or '定位与地图已确认，可执行原厂导航')
        else:
            self.notice.setText(self.mapping_progress.text())

        self.home_button.setEnabled(not mapping_busy and (can_run and self.operator.isChecked() or (live and self.session.initial_ready and self.session.verified and ready and self.operator.isChecked() and not self.session.returning and not self.session.pending)))
        cancel_available=self.session.connected and not self.demo
        self.cancel_goal.setEnabled(cancel_available and (not fresh or not s.get('task_running')))
        self.cancel_route.setEnabled(cancel_available and (not fresh or bool(s.get('task_running'))))
        self.stop_button.setEnabled(live and bool(s.get('navigation_stoppable',s.get('factory_runtime'))) and not self.session.returning)
        ending=self.session.returning and self.session.returning['mode']=='stop'
        self.stop_button.setText(('等待导航进程退出…' if self.session.returning.get('phase')=='stopping' else '正在取消目标与巡航…') if ending else '结束当前导航进程')
        if self.canvas.context=='mapping':
            stages=('传感器','三维建图','本机回读','机载同步')
            stage = self.map_stage
            capture_done = stage in ('PCD_SAVED','PCD_DOWNLOADING','PCD_VERIFIED','VM_CONVERTING',
                                     'MAP_VALIDATING','MAP_VALIDATED','JETSON_SYNCING','COMPLETED')
            statuses=(capture_done or stage in ('MAPPING','CAPTURING','SCANNING','SAVING'),
                      capture_done, stage in ('MAP_VALIDATED','JETSON_SYNCING','COMPLETED'),
                      stage=='COMPLETED')
        else:
            stages=('连接','地图一致','初始位姿','执行任务')
            statuses=(fresh,fresh and self.session.verified,
                      fresh and self.session.initial_ready and bool(s.get('pose')),
                      fresh and bool(s.get('active_goal') or s.get('task_running')))
        for index,(step,title,done) in enumerate(zip(self.steps,stages,statuses),1):
            text=f'{index:02}  {title}'
            if step.text()!=text:step.setText(text)
            color,line=('#78e9bd','#44d79d') if done else ('#b1bfd1','#414e60')
            style=f'color:{color}; background:#1c2430; padding:8px; border-bottom:2px solid {line}; font-weight:600'
            if step.styleSheet()!=style:step.setStyleSheet(style)
        cloud=self.canvas.clouds.get('mapping');valid=bool(cloud and time.monotonic()-cloud[1]<2)
        self.mapping_state.setText(('收到原厂点云\n坐标系：%s\n当前帧：%d 点 · 显示历史：%d 点'%(cloud[2],len(cloud[0]),len(self.canvas.history) if self.canvas.history is not None else 0)) if valid else '等待 /cloud_registered\n请确认现场原厂 Faster-LIO 正在运行')
        trace_status=self.canvas.mapping_trace_status()
        trace_error=s.get('cloud_status',{}).get('mapping_trace',{})
        if not self.canvas.mapping_trace and trace_error.get('ok') is False:
            trace_status+='\n'+trace_error.get('message','轨迹暂不可用')
        self.mapping_state.setText(self.mapping_state.text()+'\n'+trace_status)
        if self.canvas.saved and self.canvas.context=='mapping' and self.canvas.tilted:
            saved=self.canvas.saved
            self.mapping_state.setText(f"本地 PCD · {saved['path'].name}\n显示 {len(saved['xyz']):,} / {saved['total']:,} 点")
        observation=s.get('sensor_window',{})
        lines=[]
        for key,title in [('lidar','雷达'),('imu','底盘 IMU')]:
            row=observation.get(key,{})
            procs=row.get('processes',[])
            detail='PID %s · %ds'%(procs[0]['pid'],procs[0]['uptime']) if len(procs)==1 else '进程未确认'
            lines.append('%s %s · %.1f Hz · %s'%(title,'正常' if row.get('ok') else '等待',row.get('hz',0),detail))
        if not observation.get('ready'):
            lines.append(observation.get('last_reason') or '开始建图时会自动检查并准备雷达')
        self.mapping_driver.setText('\n'.join(lines) if live else '传感器状态待连接')
        reason = self.mapping_blocker()
        self.mapping_confirm.setEnabled(not reason)
        if reason and not self.mapping_process.active:
            self.mapping_confirm.setChecked(False)
        self.mapping_rtk.setEnabled(not reason and not self.mapping_process.active)
        self.mapping_rtk_confirm.setEnabled(not reason and self.mapping_rtk.isChecked())
        if not self.mapping_rtk.isChecked():
            self.mapping_rtk_confirm.setChecked(False)
        rtk_ready = (not self.mapping_rtk.isChecked()) or self.mapping_rtk_confirm.isChecked()
        self.mapping_start.setEnabled(not reason and self.mapping_confirm.isChecked() and rtk_ready)
        if reason:
            tip = reason
        elif self.mapping_rtk.isChecked() and not self.mapping_rtk_confirm.isChecked():
            tip = '请先确认在室外开阔环境且 RTK 当前为 Fixed 固定解'
        else:
            tip = ('已确认室外环境，启动原厂 Faster-LIO + RTK 同步记录'
                   if self.mapping_rtk.isChecked() else '已准备现场遥控，确认后启动原厂建图')
        self.mapping_start.setToolTip(tip)
        self.mapping_stop.setEnabled(self.mapping_process.can_save)
        self.mapping_name.setEnabled(not mapping_busy)
        self.mapping_retry.setVisible(not self.demo and not mapping_busy and self.mapping_batch() is not None)
        self.mapping_retry.setEnabled(not reason)
        if self.session.returning:
            self.notice.setText('已请求正常退出原厂导航，正在核验进程；退出后请重新加载地图并设置初始位姿。' if self.session.returning.get('phase')=='stopping' else '正在取消原厂目标与巡航；等待退出确认后继续。')
        elif self.session.exit_unconfirmed:self.notice.setText('导航退出尚未确认；未强制结束进程，请检查机载日志或重新连接读取状态。')
        if live:
            self.footer.setText('  '+('Nav2 接口就绪' if nav2_ready else '等待 Nav2 接口就绪')+
                '  ·  '+('雷达输入更新中' if s.get('mapping_inputs',{}).get('lidar') else '雷达暂无新数据')+
                '  ·  取消应答后仍需确认实体停止')
        elif self.session.connected and not self.demo:
            self.footer.setText('  等待实时状态更新')
        else:
            self.footer.setText('  离线编辑可用  ·  不自动连接，不启动原厂进程，不重放任务')
        while self.session.events:self.log(self.session.events.pop(0))
        self.canvas.update()

    def closeEvent(self,event):
        self.manual.release()
        if self.mapping_process.active:
            QMessageBox.information(self,'建图批次正在运行','请先停稳并结束建图，等待本次保存和同步完成。')
            event.ignore()
            return
        if self.session.busy or self.session.returning or self.session.uncertain or self.session.state.get('mapping',{}).get('active'):
            reply=QMessageBox.question(self,'机载任务仍可能运行','关闭界面不会取消机载任务。请确认现场已接管。继续关闭？',QMessageBox.Yes|QMessageBox.No,QMessageBox.No)
            if reply!=QMessageBox.Yes:event.ignore();return
        self.link.close();event.accept()
        self.manual.shutdown()
        self.battery.shutdown()
        self.video.shutdown()
