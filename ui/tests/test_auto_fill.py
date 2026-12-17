import io,hashlib,sys,tempfile,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'backend'))
from factory_console_map_service import receive_missing,missing_files

class FillTests(unittest.TestCase):
    def setUp(self):
        t=tempfile.TemporaryDirectory()
        self.addCleanup(t.cleanup)
        self.root=Path(t.name)
        self.directory=self.root/'system/map'
        self.directory.mkdir(parents=True)
        self.data={'pcd':b'FIELDS x y z\nSIZE 4 4 4\nPOINTS 1\nDATA binary\n'+bytes(12),
                   'pgm':b'P5\n2 1\n255\nAB',
                   'yaml':b'image: m.pgm\nresolution: 0.05\norigin: [0,0,0]\noccupied_thresh: 0.65\nfree_thresh: 0.25\n'}
        self.hashes={k:hashlib.sha256(v).hexdigest() for k,v in self.data.items()}
        self.files={'m.'+k:dict(bytes=len(v),sha256=self.hashes[k]) for k,v in self.data.items()}

    def fill(self,missing,stream=None,probe=lambda:[]):
        if stream is None:stream=b''.join(self.data[s] for s in missing)
        return receive_missing(self.root,self.root,'m',self.files,missing,io.BytesIO(stream),probe)

    def test_all_absent(self):
        self.assertEqual(self.fill(list(self.data))['phase'],'installed')
        self.assertEqual(missing_files(self.directory,'m',self.hashes),[])

    def test_partial(self):
        p=self.directory/'m.pcd'
        p.write_bytes(self.data['pcd'])
        stat=p.stat()
        self.fill(['pgm','yaml'])
        self.assertEqual(stat.st_ino,p.stat().st_ino)
        self.assertEqual(stat.st_mtime_ns,p.stat().st_mtime_ns)

    def test_conflict(self):
        p=self.directory/'m.pgm'
        p.write_bytes(b'other')
        with self.assertRaises(ValueError):self.fill(['pcd','yaml'])
        self.assertEqual(p.read_bytes(),b'other')
        self.assertFalse((self.directory/'m.yaml').exists())

    def test_broken_transfer(self):
        with self.assertRaises(ValueError):self.fill(list(self.data),b'ab')
        self.assertFalse(list(self.directory.iterdir()))

    def test_busy(self):
        with self.assertRaises(RuntimeError):self.fill(list(self.data),probe=lambda:[{'pid':123}])
        self.assertFalse(list(self.directory.iterdir()))

    def test_ui_repairs_once_and_verifies_again(self):
        from unittest.mock import patch,Mock
        from PyQt5.QtWidgets import QApplication
        from ui import window
        app=QApplication.instance() or QApplication([])
        with patch.object(window,'ROOT',self.root):
            self.fill(list(self.data))
            self.directory.rename(self.root/'factory')
            (self.root/'maps').mkdir()
            (self.root/'factory').rename(self.root/'maps/factory')
            w=window.ConsoleWindow()
            w.timer.stop()
            w.session.send=Mock()
            w.session.hello('test')
            w.session.seen=w.session.clock()
            w.session.state={'navigation_runtime':{'idle':True}}
            w.map_endpoint=('ysc@10.119.1.171','')
            w.auto_fill.blockSignals(True)
            w.auto_fill.setChecked(True)
            def reply():
                w.packet(dict(type='reply',id=w.verify_id,ok=False,epoch='test',missing=['pcd']))
            with patch.object(window,'upload_missing') as upload, patch.object(window.QThreadPool,'globalInstance') as pool:
                pool.return_value.start.side_effect=lambda work:work.run()
                w.verify_map()
                reply()
                upload.assert_called_once()
                self.assertEqual(w.session.send.call_count,2)
                reply()
                upload.assert_called_once()
                w.auto_fill.setChecked(False)
                w.verify_map()
                reply()
                upload.assert_called_once()
            w.close()
