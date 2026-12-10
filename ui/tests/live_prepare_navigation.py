"""Exercise UI map verification/preparation against real factory processes; send no pose or goal."""
from pathlib import Path
import json,time,sys,signal
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT))
from PyQt5.QtWidgets import QApplication
from PyQt5.QtCore import QTimer
from ui.window import ConsoleWindow
app=QApplication([]);w=ConsoleWindow();w.show();
signal.signal(signal.SIGTERM,lambda *a:(w.link.close(),w.video.shutdown(),app.quit()));
start=time.monotonic();stage='connect';out=ROOT/'results/ui_navigation_preparation.json'
for i,p in enumerate(w.map_entries):
 if p.stem=='indoor_20261209_1_edit':w.map_combo.setCurrentIndex(i);break
w.connect_robot()
def tick():
 global stage
 s=w.session.state
 if time.monotonic()-start>120:
  out.write_text(json.dumps({'passed':False,'stage':stage,'activity':w.activity.toPlainText()},indent=2));timer.stop();return
 if stage=='connect' and w.session.fresh:w.verify_map();stage='verify'
 elif stage=='verify' and s.get('map_files_verified'):w.prepare_button.click();stage='prepare'
 elif stage=='prepare' and w.session.verified and s.get('factory_runtime') and s.get('initialpose_ready'):
  result={'passed':True,'scope':'real UI map verification and factory preparation only; no pose or motion goal',
          'runtime_pcd':s.get('runtime_pcd'),'initial_button_enabled':w.initial_button.isEnabled(),'execute_enabled':w.execute_button.isEnabled(),'execute_reason':w.execute_button.toolTip(),'state':s,'activity':w.activity.toPlainText(),'elapsed':time.monotonic()-start}
  out.write_text(json.dumps(result,indent=2));w.grab().save(str(ROOT/'results/ui_navigation_prepared.png'));timer.stop();print('FACTORY_MAP_PREPARED_NO_GOAL',flush=True)
timer=QTimer();timer.timeout.connect(tick);timer.start(500)
app.exec_()
