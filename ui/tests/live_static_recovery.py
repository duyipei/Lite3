"""Visible real-device UI exercise: no initial-pose, goal, route or velocity publishing."""
import json,os,sys,time,traceback
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT))
from PyQt5.QtWidgets import QApplication
from PyQt5.QtCore import QTimer
from ui.window import ConsoleWindow
app=QApplication([]);w=ConsoleWindow();w.setWindowTitle('Lite3 · 原厂建图静态联调');w.show()
out=ROOT/'results/ui_live_recovery';out.mkdir(exist_ok=True)
name='ui_static_'+time.strftime('%Y%m%d_%H%M%S');report={'map_name':name,'scope':'real stationary sensor and UI mapping; no motion goal','stages':[]}
stage='connect';started=time.monotonic();changed=started;cloud_frames=0
for i,p in enumerate(w.map_entries):
 if p.stem=='indoor_20261209_1_edit':w.map_combo.setCurrentIndex(i);break
w.connect_robot()
def save():
 (out/'progress.json').write_text(json.dumps(report,indent=2))
def advance(value):
 global stage,changed
 report['stages'].append({'stage':stage,'elapsed':time.monotonic()-started});stage=value;changed=time.monotonic();report['current_stage']=value;save();print(value,flush=True)
def fail(error):
 report.update(passed=False,error=str(error),stage=stage,activity=w.activity.toPlainText());save();w.grab().save(str(out/'failure.png'));timer.stop();w.link.close();w.video.shutdown();QTimer.singleShot(1200,app.quit)
def tick():
 global cloud_frames
 try:
  if time.monotonic()-started>360:raise RuntimeError('Static UI test timeout')
  s=w.session.state
  if stage=='connect' and w.session.fresh:
   w.verify_map();advance('verify')
  elif stage=='verify' and s.get('map_files_verified'):
   report['navigation_before']={'initial_button_enabled':w.initial_button.isEnabled(),'execute_enabled':w.execute_button.isEnabled(),'execute_reason':w.execute_button.toolTip(),'localization':s.get('localization'),'lifecycle':s.get('lifecycle')}
   w.grab().save(str(out/'navigation_checks.png'))
   if s.get('factory_runtime'):w.finish_navigation();advance('stop_navigation')
   else:advance('start_mapping')
  elif stage=='stop_navigation' and not s.get('factory_runtime') and not w.session.returning:
   advance('start_mapping')
  elif stage=='start_mapping':
   w.page('mapping');w.mapping_name.setText(name);w.mapping_confirm.setChecked(True);w.refresh()
   if w.mapping_start.isEnabled():w.mapping_start.click();advance('mapping')
  elif stage=='mapping':
   m=s.get('mapping',{})
   if m.get('phase')=='failed' and m.get('name')==name:raise RuntimeError(m.get('error','Mapping failed'))
   if m.get('active') and m.get('name')==name and time.monotonic()-changed>40:
    report['mapping_state']=m;report['cloud_count']=len(w.canvas.history) if w.canvas.history is not None else 0;report['cloud_status']=s.get('cloud_status')
    w.grab().save(str(out/'mapping_live.png'));w.mapping_stop.click();advance('saving')
  elif stage=='saving':
   m=s.get('mapping',{})
   if m.get('phase')=='failed':raise RuntimeError(m.get('error','Save failed'))
   if m.get('phase')=='saved':report['saved']=m;advance('conversion')
  elif stage=='conversion':
   if w.mapping_progress.text().startswith('转换或同步未完成'):raise RuntimeError(w.mapping_progress.text())
   if w.mapping_progress.text().startswith('已保存并同步'):
    report.update(passed=True,elapsed=time.monotonic()-started,activity=w.activity.toPlainText(),yaml=str(ROOT/'maps/factory'/(name+'.yaml')))
    w.grab().save(str(out/'saved_synced.png'));save();timer.stop();w.link.close();w.video.shutdown();QTimer.singleShot(1200,app.quit)
 except Exception as e:fail(e)
timer=QTimer();timer.timeout.connect(tick);timer.start(500)
app.exec_()
raise SystemExit(0 if report.get('passed') else 1)
