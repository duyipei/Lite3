"""软件渲染的地图/XYZ 点云视口；渲染不依赖 Jetson GPU 或虚拟机 OpenGL。"""
import math
import time
import numpy as np
from PyQt5.QtCore import Qt,QPointF,pyqtSignal,QRectF
from PyQt5.QtGui import QColor,QPen,QPainter,QImage,QTransform,QPolygonF,QFont
from PyQt5.QtWidgets import QWidget
from . import cloud_view
from .backend.factory_console_model import pixel_to_world
from .backend.console_cloud import decode_cloud,MAX_TRACE_POINTS


class MapCanvas(QWidget):
    pointPicked=pyqtSignal(dict)
    cursorMoved=pyqtSignal(float,float)
    resetView=pyqtSignal()
    def __init__(self,parent=None):
        super().__init__(parent)
        self.setMinimumSize(480,420);self.setMouseTracking(True)
        self.local_map=None;self.bitmap=None;self.center=np.zeros(2);self.scale=28.
        self.mode='pan';self.tilted=False;self.camera_yaw=0.;self.camera_pitch=.85
        self.center_z=0.
        self.saved=None
        self.loading=''
        self.upper=100
        self.slicing=False
        self.cache_key=None
        self.cache_image=None
        self.camera_yaw=-.55
        self.camera_pitch=1.02
        self.context='navigation';self.clouds={};self.history=None;self.history_frame=None
        self.pose=None;self.path=[];self.route=[];self.initial=None;self.target=None
        self.drag=None;self.hover=None;self.allow_nav_cloud=False;self.show_cloud=True
        self.mapping_trace=None;self.show_mapping_trace=True
        self.message='选择地图，或连接正在运行的原厂建图'

    def set_map(self,local_map):
        self.local_map=local_map;d=local_map['descriptor']
        grid=np.asarray(local_map['data'],dtype=np.int8).reshape(d['height'],d['width'])[::-1]
        pixels=np.empty((*grid.shape,4),dtype=np.uint8)
        pixels[:]=[24,32,44,255];pixels[grid==0]=[57,73,91,255];pixels[grid==100]=[181,202,218,255]
        pixels=np.ascontiguousarray(pixels)
        self.bitmap=QImage(pixels.data,d['width'],d['height'],d['width']*4,QImage.Format_RGBA8888).copy()
        self.fit_map();self.update()

    def clear_saved(self):
        self.saved=None
        self.loading=''
        self.cache_key=self.cache_image=None
        self.update()

    def set_saved(self,path,xyz,total,standalone=False):
        self.saved=dict(path=path,xyz=xyz,total=total,limits=cloud_view.bounds(xyz),standalone=standalone)
        self.loading=''
        self.cache_key=None
        if self.tilted:self.fit_map()
        self.update()

    def set_3d(self,enabled):
        self.mode='pan'
        self.drag=None
        if self.tilted!=enabled:
            self.tilted=enabled
            self.fit_map()
        self.update()

    def preset(self,name):
        self.camera_yaw,self.camera_pitch={
            '立体':(-1.16,1.02),'俯视':(0.,0.),'正视':(0.,math.pi/2),
            '侧视':(-math.pi/2,math.pi/2)}[name]
        self.fit_map()
        self.update()

    def move_camera(self,dx,dy):
        r,u,_=cloud_view.basis(self.camera_yaw,self.camera_pitch)
        shift=(-dx*r+dy*u)/self.scale
        self.center+=shift[:2]
        self.center_z+=shift[2]

    def view_points(self):
        if self.saved:return self.saved['xyz']
        if self.context=='mapping':return self.history
        return None

    def fit_map(self):
        if self.tilted:
            pts=self.view_points()
            if pts is not None and len(pts):
                low,high=self.saved['limits'] if self.saved else cloud_view.bounds(pts)
                if self.context=='mapping' and self.mapping_trace and not (self.saved and self.saved['standalone']):
                    trace=self.mapping_trace['points']
                    low=np.minimum(low,trace.min(axis=0))
                    high=np.maximum(high,trace.max(axis=0))
                mid=(low+high)/2
                self.center=mid[:2].copy()
                self.center_z=mid[2]
                extent=np.abs(cloud_view.basis(self.camera_yaw,self.camera_pitch)[:2])@(high-low)
                self.scale=max(.02,min(max(self.width()-44,50)/max(extent[0],1),
                                       max(self.height()-88,50)/max(extent[1],1)))
                self.update()
                return
        self.center_z=0.
        if self.context=='mapping' and self.history is not None and len(self.history):
            points=self.history[:,:2];low=np.percentile(points,1,axis=0);high=np.percentile(points,99,axis=0)
            if self.mapping_trace and self.mapping_trace['frame']==self.history_frame:
                low=np.minimum(low,self.mapping_trace['points'][:,:2].min(axis=0))
                high=np.maximum(high,self.mapping_trace['points'][:,:2].max(axis=0))
        elif self.context=='mapping' and self.mapping_trace:
            points=self.mapping_trace['points'][:,:2];low=points.min(axis=0);high=points.max(axis=0)
        elif self.local_map:
            d=self.local_map['descriptor'];corners=np.array([pixel_to_world(x,y,d) for x,y in [(0,0),(d['width'],0),(0,d['height']),(d['width'],d['height'])]])
            low=corners.min(axis=0);high=corners.max(axis=0)
        else:return
        self.center=(low+high)/2
        self.scale=max(1,min((self.width()-100)/max(high[0]-low[0],1),(self.height()-100)/max(high[1]-low[1],1)))
        self.update()

    def project(self,points):
        p=np.asarray(points,dtype=float)
        if p.ndim==1:p=p.reshape(1,-1)
        dx=p[:,0]-self.center[0];dy=p[:,1]-self.center[1]
        if self.tilted:
            a=self.camera_yaw;u=np.cos(a)*dx-np.sin(a)*dy
            z=(p[:,2] if p.shape[1]>2 else 0)-self.center_z
            v=(np.sin(a)*dx+np.cos(a)*dy)*np.cos(self.camera_pitch)+z*np.sin(self.camera_pitch)
        else:u,v=dx,dy
        return np.column_stack([self.width()/2+u*self.scale,self.height()/2-v*self.scale])

    def unproject(self,pos):
        return (self.center[0]+(pos.x()-self.width()/2)/self.scale,
                self.center[1]-(pos.y()-self.height()/2)/self.scale)

    def cloud(self,kind,points,frame):
        previous=self.clouds.get(kind)
        self.clouds[kind]=(points,time.monotonic(),frame)
        if kind=='mapping':
            self.cache_key=None
            if self.history_frame!=frame or previous is None or (not self.mapping_trace and time.monotonic()-previous[1]>2):
                self.history=None;self.history_frame=frame
            if self.history is not None and len(self.history)+len(points)>240000:
                self.history=self.history[::2]
            self.history=points.copy() if self.history is None else np.concatenate([self.history,points])
            if previous is None and self.context=='mapping':self.fit_map()
        self.update()

    def set_context(self,context):
        if self.context!=context:self.clear_saved()
        self.context=context;self.mode='pan';self.drag=None
        self.tilted=context=='mapping'
        self.fit_map();self.update()

    def receive_mapping_trace(self,packet):
        points=decode_cloud(packet)
        if not 1<=len(points)<=MAX_TRACE_POINTS:raise ValueError('建图轨迹点数无效')
        frame=packet['frame'].lstrip('/');session=packet['session_id']
        pose=packet['pose'];values=[float(pose[k]) for k in ('x','y','z','yaw')]
        if not frame or not isinstance(session,str) or not np.isfinite(values).all():
            raise ValueError('建图轨迹信息无效')
        if not np.allclose(points[-1],values[:3],rtol=0,atol=.001):
            raise ValueError('建图当前位置与轨迹末点不一致')
        previous=self.mapping_trace
        if previous and previous['session_id']==session and packet['stamp_ns']<previous['stamp_ns']:return
        if previous and previous['session_id']!=session:
            self.clouds.pop('mapping',None);self.history=None;self.history_frame=None
        self.mapping_trace=dict(points=points,pose=dict(zip(('x','y','z','yaw'),values)),
            frame=frame,session_id=session,stamp_ns=packet['stamp_ns'],seen=time.monotonic(),
            startup_seconds=packet.get('startup_seconds',0.),startup_shift_m=packet.get('startup_shift_m'))
        if previous is None and self.context=='mapping' and self.history is None:self.fit_map()
        self.update()

    def mapping_trace_status(self):
        trace=self.mapping_trace
        if not trace:return '等待原厂 /path 建图轨迹'
        cloud=self.clouds.get('mapping')
        if cloud and cloud[2].lstrip('/')!=trace['frame']:return '轨迹与点云坐标系不一致，已隐藏轨迹'
        live=time.monotonic()-trace['seen']<2
        return '建图轨迹 %d 点 · %s · %s'%(len(trace['points']),trace['frame'],'更新中' if live else '已暂停更新')

    def paintEvent(self,event):
        p=QPainter(self);p.setRenderHint(QPainter.Antialiasing);p.fillRect(self.rect(),QColor('#0d141e'))
        step=1
        while step*self.scale<40:step*=2
        while step*self.scale>130 and step>.125:step/=2
        span=max(self.width(),self.height())/max(self.scale,.01)*2
        p.setPen(QPen(QColor('#1b2837'),1))
        for axis in [0,1]:
            first=math.floor((self.center[axis]-span)/step)
            for index in range(first,first+min(200,int(span*2/step)+2)):
                a=self.center.copy();b=a.copy();a[axis]=b[axis]=index*step;a[1-axis]-=span;b[1-axis]+=span
                line=self.project([a,b]);p.drawLine(QPointF(*line[0]),QPointF(*line[1]))
        if not self.tilted and self.context=='navigation' and self.bitmap and self.local_map:
            d=self.local_map['descriptor'];origin=np.array(pixel_to_world(0,0,d));col=np.array(pixel_to_world(1,0,d));row=np.array(pixel_to_world(0,1,d))
            a,b,c=self.project([origin,col,row]);u=b-a;v=c-a
            p.save();p.setTransform(QTransform(u[0],u[1],v[0],v[1],a[0],a[1]));p.drawImage(0,0,self.bitmap);p.restore()
        if not self.tilted and self.context=='navigation':
            self.polyline(p,self.path,'#4af5a7',2)
            self.polyline(p,[[x['x'],x['y']] for x in self.route],'#ffc354',1.5,dashed=True)
        cloud=self.clouds.get(self.context)
        cloud_live=bool(cloud and time.monotonic()-cloud[1]<2)
        xyz=None
        paused_cloud=bool(self.context=='mapping' and cloud and not cloud_live and self.history is not None)
        standalone=bool(self.tilted and self.saved and self.saved['standalone'])
        if self.tilted:
            pts=self.view_points()
            if pts is not None and len(pts) and (self.saved or self.show_cloud):
                origin=(*self.center,self.center_z)
                matrix=cloud_view.basis(self.camera_yaw,self.camera_pitch)
                coarse=self.drag is not None or self.slicing
                key=(id(pts),origin,self.camera_yaw,self.camera_pitch,self.scale,
                     self.width(),self.height(),self.upper,coarse)
                if key!=self.cache_key:
                    limits=self.saved['limits'] if self.saved else cloud_view.bounds(pts)
                    self.slice_z=None if self.upper==100 else limits[0,2]+(limits[1,2]-limits[0,2])*self.upper/100
                    self.cache_image=cloud_view.render(pts,origin,matrix,self.scale,
                        self.width(),self.height(),limits,self.slice_z,coarse)
                    self.cache_key=key
                p.drawImage(0,0,self.cache_image)
            if self.context=='navigation' and not standalone:
                self.polyline(p,self.path,'#4af5a7',2)
                self.polyline(p,[[x['x'],x['y']] for x in self.route],'#ffc354',1.5,dashed=True)
        if not standalone and not (self.tilted and self.context=='mapping') and self.show_cloud and (cloud_live or paused_cloud) and (self.context=='mapping' or self.allow_nav_cloud):
            xyz=self.history if self.context=='mapping' else cloud[0]
            if xyz is not None and len(xyz):
                projected=self.project(xyz)
                keep=(projected[:,0]>0)&(projected[:,0]<self.width())&(projected[:,1]>0)&(projected[:,1]<self.height())
                projected=projected[keep];heights=xyz[keep,2]
                bins=np.clip(((heights+.5)/.45).astype(int),0,5)
                for group,color in enumerate(['#548cf0','#48b4ff','#45deea','#8df2cc','#c5f490','#ddf1ba']):
                    p.setPen(QPen(QColor(color),2))
                    subset=projected[bins==group]
                    if len(subset):p.drawPoints(QPolygonF([QPointF(x,y) for x,y in subset]))
        if not standalone and self.context=='mapping' and self.show_mapping_trace and self.mapping_trace:
            trace=self.mapping_trace
            if not cloud or cloud[2].lstrip('/')==trace['frame']:
                self.polyline(p,trace['points'],'#0d141e',5)
                self.polyline(p,trace['points'],'#ffc04a',2.5)
                x,y,z=map(float,trace['points'][0])
                self.marker(p,dict(x=x,y=y,z=z,yaw=0),'#ffc04a','起',heading=False)
                self.robot(p,trace['pose'])
        if not standalone and self.context=='navigation':
            if self.initial:self.marker(p,self.initial,'#a9baff','H')
            if self.target:self.marker(p,self.target,'#ffc04a','G')
            for i,point in enumerate(self.route):self.marker(p,point,'#ffc04a',str(i+1))
            if self.pose:self.robot(p,self.pose)
        if self.drag and self.mode!='pan':
            p.setPen(QPen(QColor('#75c2ff'),2));p.drawLine(self.drag,self.hover or self.drag)
        # Keep the readouts legible even when a dense scan extends under them.
        compact=self.width()<380
        font=QFont(self.font())
        font.setPixelSize(11 if compact else 13)
        p.setFont(font)
        p.setPen(QColor('#bdd0de'))
        if cloud_live and (self.context=='mapping' or self.allow_nav_cloud):
            detail='%s  ·  本帧 %s 点  ·  显示 %s 点'%(cloud[2],cloud[0].shape[0],len(xyz) if xyz is not None else 0)
        elif paused_cloud:detail='历史点云 · 已暂停更新'
        else:detail='等待原厂点云' if self.context=='mapping' else ('设置初始位姿后显示定位点云' if not self.allow_nav_cloud else '等待有效 TF 与新鲜点云')
        if self.tilted:
            points=self.view_points()
            if self.saved:
                detail=f"{self.saved['path'].stem} · PCD · {len(points):,} 点"
            elif self.loading:detail=self.loading
            elif self.context=='mapping' and points is not None:
                detail=('实时建图' if cloud_live else '历史点云')+f' · {len(points):,} 点'
            elif not cloud_live:detail='暂无三维点云 · 可打开本地 PCD'
            if points is not None and self.upper<100 and getattr(self,'slice_z',None) is not None:
                detail+=f' · Z ≤ {self.slice_z:.2f} m'
        lines=[detail]
        if not standalone and self.context=='mapping' and self.show_mapping_trace and (not self.saved or self.mapping_trace):
            lines.append(self.mapping_trace_status())
        metrics=p.fontMetrics()
        for row,text in enumerate(lines):
            text=metrics.elidedText(text,Qt.ElideRight,self.width()-32)
            top=8+row*21
            p.fillRect(8,top,metrics.horizontalAdvance(text)+16,21,QColor(8,19,30,211))
            p.setPen(QColor('#ffc04a' if row else '#c2d6e6'))
            p.drawText(16,top+15,text)
        p.setPen(QPen(QColor('#b0c4d7'),2));bar=max(30,min(150,int(self.scale*step)))
        p.drawLine(22,self.height()-30,22+bar,self.height()-30)
        p.drawText(22,self.height()-39,'%.2g m'%(bar/self.scale))
        if self.tilted:
            p.save()
            corner=QPointF(self.width()-44,self.height()-55)
            axes=cloud_view.basis(self.camera_yaw,self.camera_pitch)
            for k in np.argsort(axes[2]):
                vec=QPointF(axes[0,k],-axes[1,k])
                p.setPen(QPen(QColor(('#ff826e','#6ee2b1','#61bdff')[k]),2))
                p.drawLine(corner,corner+vec*23)
                p.drawText(QRectF(corner+vec*33-QPointF(7,8),QPointF(corner+vec*33+QPointF(7,8))),Qt.AlignCenter,'XYZ'[k])
            p.restore()
            p.setPen(QColor('#bed0e6'))
            if self.width()>370:p.drawText(16,self.height()-9,'左键旋转 · 右键平移 · 滚轮缩放 · 双击复位')
            return
        p.setPen(QColor('#98aac1'));p.drawText(self.width()-155,self.height()-20,'拖拽平移 · 滚轮缩放')
        if not self.local_map and self.context=='navigation':
            p.setPen(QColor('#bed0e6'));p.drawText(self.rect(),Qt.AlignCenter,self.message)

    def polyline(self,p,points,color,width,dashed=False):
        if len(points)<2:return
        p.setPen(QPen(QColor(color),width,Qt.DashLine if dashed else Qt.SolidLine))
        p.drawPolyline(QPolygonF([QPointF(x,y) for x,y in self.project(points)]))

    def marker(self,p,point,color,label,heading=True):
        z=point.get('z',0.)
        pos=self.project([point['x'],point['y'],z])[0];a=QPointF(*pos)
        p.setPen(QPen(QColor(color),2));p.setBrush(QColor('#101822'));p.drawEllipse(a,10,10)
        p.setPen(QColor(color));p.drawText(QRectF(pos[0]-10,pos[1]-10,20,20),Qt.AlignCenter,label)
        if heading:
            end=self.project([point['x']+.5*math.cos(point['yaw']),point['y']+.5*math.sin(point['yaw']),z])[0]
            p.drawLine(a,QPointF(*end))

    def robot(self,p,pose):
        x,y,yaw=pose['x'],pose['y'],pose['yaw']
        v=np.array([[.35,0],[-.23,.2],[-.12,0],[-.23,-.2]])
        rot=np.array([[math.cos(yaw),-math.sin(yaw)],[math.sin(yaw),math.cos(yaw)]])
        xy=v@rot.T+[x,y]
        vertices=self.project(np.column_stack([xy,np.full(len(xy),pose.get('z',0.))]))
        p.setBrush(QColor('#00ed92'));p.setPen(QPen(QColor('#dcfff0'),1.5))
        p.drawPolygon(QPolygonF([QPointF(*a) for a in vertices]))

    def mousePressEvent(self,event):
        if event.button() not in [Qt.LeftButton,Qt.MiddleButton,Qt.RightButton]:return
        self.drag=QPointF(event.pos());self.hover=self.drag;self.previous=event.pos()
        self.panning=event.button()!=Qt.LeftButton or self.mode=='pan' or self.tilted

    def mouseMoveEvent(self,event):
        self.hover=QPointF(event.pos())
        if not self.tilted:self.cursorMoved.emit(*self.unproject(event.pos()))
        if self.drag and self.panning:
            delta=event.pos()-self.previous;self.previous=event.pos()
            if self.tilted:
                if event.buttons()&Qt.LeftButton and not event.modifiers()&Qt.ShiftModifier:
                    self.camera_yaw=(self.camera_yaw+delta.x()*.009)%(2*math.pi)
                    self.camera_pitch=float(np.clip(self.camera_pitch+delta.y()*.009,0,math.pi))
                else:
                    self.move_camera(delta.x(),delta.y())
            else:
                self.center+=np.array([-delta.x(),delta.y()])/self.scale
        self.update()

    def mouseReleaseEvent(self,event):
        if self.drag is not None and not self.panning and self.context=='navigation' and self.local_map:
            x,y=self.unproject(self.drag);end=self.unproject(event.pos());dx,dy=end[0]-x,end[1]-y
            yaw=math.atan2(dy,dx) if math.hypot(dx,dy)>.03 else 0
            self.pointPicked.emit(dict(x=x,y=y,yaw=yaw))
        self.drag=None;self.update()

    def mouseDoubleClickEvent(self,event):
        if self.tilted:
            self.drag=None
            self.preset('立体')
            self.resetView.emit()

    def wheelEvent(self,event):
        factor=1.15 if event.angleDelta().y()>0 else 1/1.15
        old=self.scale
        self.scale=min(1200,max(.02,self.scale*factor)) if self.tilted else min(600,max(.3,self.scale*factor))
        if self.tilted:
            self.move_camera((event.x()-self.width()/2)*(1-self.scale/old),
                             (event.y()-self.height()/2)*(1-self.scale/old))
        self.update()
