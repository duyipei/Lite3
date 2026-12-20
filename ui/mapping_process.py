"""Run the same factory mapping command from the desktop and relay its progress."""
import json
import sys

from PyQt5.QtCore import QObject, QProcess, pyqtSignal

from scripts.factory_mapping import UI_EVENT
from .transport import ROOT


class FactoryMappingProcess(QObject):
    progress = pyqtSignal(str, str)
    completed = pyqtSignal(str)
    failed = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.process = None
        self.stage = ''

    @property
    def active(self):
        return self.process is not None

    @property
    def can_save(self):
        return self.active and self.stage in ('CAPTURING', 'SCANNING', 'STOP_FAILED')

    def start(self, name, robot, key, resume=False, rtk=False, rtk_outdoor=False):
        if self.active:
            raise ValueError('建图批次正在运行')
        if rtk and not rtk_outdoor:
            raise ValueError('RTK 辅助建图仅限室外使用，需先确认室外环境与 RTK Fixed')
        self.output = b''
        self.diagnostics = b''
        self.result = None
        self.error = ''
        self.stage = ''
        process = QProcess(self)
        self.process = process
        process.setWorkingDirectory(str(ROOT))
        process.readyReadStandardOutput.connect(self.read_output)
        process.readyReadStandardError.connect(self.read_error)
        process.finished.connect(self.finish)
        process.errorOccurred.connect(self.process_error)
        args = ['-u', str(ROOT / 'scripts/factory_mapping.py'), '--ui-worker',
                '--robot', robot, '--key', key]
        if rtk:
            args += ['--rtk', '--rtk-outdoor']
        args.append(name)
        if resume:
            args.append('--resume')
        process.start(sys.executable, args)

    def save(self):
        if not self.can_save or self.process.write(b'stop\n') < 0:
            return
        self.stage = 'SAVING'
        self.progress.emit('SAVING', '已请求保存，等待原厂建图正常退出')

    def read_output(self):
        data = self.output + bytes(self.process.readAllStandardOutput())
        lines = data.split(b'\n')
        self.output = lines.pop()
        for line in lines:
            text = line.decode(errors='replace')
            if not text.startswith(UI_EVENT):
                continue
            try:
                event = json.loads(text[len(UI_EVENT):])
                stage, detail = event['stage'], event['detail']
            except (ValueError, KeyError, TypeError):
                continue
            if stage == 'COMPLETED':
                self.result = detail
            elif stage == 'FAILED':
                self.error = detail
            elif self.stage != 'SAVING' or stage not in ('CAPTURING', 'SCANNING'):
                self.stage = stage
                self.progress.emit(stage, detail)

    def read_error(self):
        self.diagnostics = (self.diagnostics + bytes(self.process.readAllStandardError()))[-4000:]

    def process_error(self, error):
        if error == QProcess.FailedToStart:
            self.error = self.process.errorString()
            self.finish(-1, QProcess.CrashExit)

    def finish(self, code, status):
        if not self.active:
            return
        self.read_output()
        self.read_error()
        process, self.process = self.process, None
        process.deleteLater()
        if code == 0 and status == QProcess.NormalExit and self.result:
            self.completed.emit(self.result)
        else:
            lines = self.diagnostics.decode(errors='replace').strip().splitlines()
            details = [line for line in lines if not line.startswith('已保留本次批次。')]
            summary = '\n'.join(details[-3:])
            self.failed.emit(summary or self.error or '建图脚本已退出，请检查本批次日志')
