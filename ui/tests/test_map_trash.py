import os
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from PyQt5.QtWidgets import QApplication, QMessageBox
from ui import window
from ui.map_trash import move_to_trash


class MapTrashTests(unittest.TestCase):
    def setUp(self):
        self.app=QApplication.instance() or QApplication([])
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name)
        self.maps=self.root/'maps'
        self.library=self.maps/'factory'
        self.library.mkdir(parents=True)
        self.path=self.library/'test.yaml'
        self.path.write_text('image: test.pgm\nresolution: 0.05\norigin: [0,0,0]\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
        self.path.with_suffix('.pgm').write_bytes(b'P5\n2 2\n255\nABCD')
        self.path.with_suffix('.pcd').write_bytes(b'fixture')
        self.store=self.root/'store'
        root=patch.multiple(window,ROOT=self.root,STORE=self.store)
        root.start()
        self.addCleanup(root.stop)
        self.w=window.ConsoleWindow()
        self.addCleanup(self.w.close)
        self.addCleanup(setattr,self.w.session,"state",{})
        self.w.timer.stop()

    def answer(self,role):
        def click(box):
            next(b for b in box.buttons() if box.buttonRole(b)==role).click()
        with patch.object(QMessageBox,'exec_',click):
            self.w.delete_map_button.click()

    def test_cancel(self):
        self.answer(QMessageBox.RejectRole)
        self.assertTrue(self.path.exists())
        self.assertEqual(self.w.map_combo.count(),1)

    def test_confirm_and_restore(self):
        originals={p.name:p.read_bytes() for p in self.library.iterdir()}
        self.answer(QMessageBox.DestructiveRole)
        self.assertFalse(list(self.library.iterdir()))
        self.assertEqual(self.w.map_combo.count(),0)
        self.assertIsNone(self.w.session.selected)
        self.assertIsNone(self.w.canvas.bitmap)
        self.assertFalse(self.w.delete_map_button.isEnabled())
        folder=next((self.maps/'trash').iterdir())
        for p in folder.iterdir():
            p.rename(self.library/p.name)
        self.assertEqual(originals,{p.name:p.read_bytes() for p in self.library.iterdir()})

    def test_busy(self):
        for state in ({'factory_runtime':True},{'mapping':{'active':True}},{'task_running':True}):
            self.w.session.state=state
            self.assertTrue(self.w.deletion_blocker())
        self.assertTrue(self.path.exists())

    def test_external_kept(self):
        for p in self.library.iterdir():
            (self.root/p.name).write_bytes(p.read_bytes())
        with patch.object(window.QFileDialog,'getOpenFileName',return_value=(str(self.root/'test.yaml'),'')):
            self.w.add_map()
        self.answer(QMessageBox.DestructiveRole)
        self.assertTrue((self.root/'test.yaml').exists())
        self.assertTrue(self.path.exists())
        self.assertEqual(self.w.map_combo.count(),1)

    def test_shared_image(self):
        (self.library/'other.yaml').write_text(self.path.read_text())
        with self.assertRaises(ValueError):
            move_to_trash(self.path,self.maps)

    def test_completed_batch_appears_without_changing_current_map(self):
        batch=self.store/'scan'
        files={}
        for ext,folder in (('pcd','input'),('pgm','output'),('yaml','output')):
            path=batch/folder/('scan.'+ext)
            path.parent.mkdir(parents=True,exist_ok=True)
            data=self.path.with_suffix('.'+ext).read_bytes().replace(b'test.pgm',b'scan.pgm')
            path.write_bytes(data)
            files[path.name]={'bytes':len(data)}
        (batch/'sync').mkdir()
        (batch/'sync/sync_result.json').write_text(json.dumps(
            dict(name='scan',batch='factory_console_mapping_cli_scan',files=files)))
        state=dict(name='scan',batch='factory_console_mapping_cli_scan',stage='JETSON_SYNCING')
        manifest=batch/'manifest.json'
        manifest.write_text(json.dumps(state))
        selected=self.w.session.selected
        self.w.refresh_completed_maps()
        self.assertEqual(self.w.map_combo.count(),1)
        manifest.write_text(json.dumps(dict(state,stage='COMPLETED')))
        self.w.refresh_completed_maps()
        self.w.refresh_completed_maps()
        self.assertEqual(self.w.map_combo.count(),2)
        self.assertIs(self.w.session.selected,selected)
        self.w.map_combo.setCurrentIndex(1)
        self.assertEqual(self.w.session.selected[0],'scan')
        self.assertEqual(window.companion(self.w.session.selected[1]['yaml']),batch/'input/scan.pcd')
        self.answer(QMessageBox.DestructiveRole)
        self.w.refresh_completed_maps()
        self.assertEqual(self.w.map_combo.count(),1)
        self.assertTrue(manifest.is_file())
        self.assertTrue(self.path.exists())

    def test_rollback(self):
        rename=Path.rename
        def fail_second(path,dest):
            if path.suffix=='.pgm':raise OSError('test')
            return rename(path,dest)
        with patch.object(Path,'rename',fail_second),self.assertRaises(OSError):
            move_to_trash(self.path,self.maps)
        self.assertEqual(len(list(self.library.iterdir())),3)
