"""Actual Qt input events; all tests run offline without a robot connection."""
import os,unittest
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from PyQt5.QtCore import Qt,QPoint,QPointF
from PyQt5.QtGui import QWheelEvent
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication,QComboBox,QDoubleSpinBox,QStyle,QStyleOptionSpinBox
from ui.widgets import ClickComboBox,ClickDoubleSpinBox
from ui.window import STYLE,ConsoleWindow


def wheel(widget,delta=120):
    pos=QPointF(widget.rect().center())
    event=QWheelEvent(pos,QPointF(widget.mapToGlobal(pos.toPoint())),QPoint(),QPoint(0,delta),Qt.NoButton,Qt.NoModifier,Qt.ScrollUpdate,False)
    QApplication.sendEvent(widget,event)


class ExplicitControlsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])

    def test_combo_never_changes_with_wheel_even_when_focused(self):
        combo=ClickComboBox();combo.addItems(['a','b','c']);combo.setCurrentIndex(1);combo.show()
        for focus in (False,True):
            combo.setFocus() if focus else combo.clearFocus()
            wheel(combo,120);wheel(combo,-120)
            self.assertEqual(combo.currentIndex(),1)
        combo.close()

    def test_combo_opens_by_click_and_item_is_chosen_by_click(self):
        combo=ClickComboBox();combo.setStyleSheet(STYLE);combo.addItems(['first','second','third']);combo.resize(220,36);combo.show()
        QTest.mouseClick(combo,Qt.LeftButton,pos=QPoint(combo.width()-12,combo.height()//2));QTest.qWait(250)
        self.assertTrue(combo.view().isVisible())
        wheel(combo.view().viewport(),-120);self.assertEqual(combo.currentIndex(),0)
        rect=combo.view().visualRect(combo.model().index(1,0))
        QTest.mouseMove(combo.view().viewport(),rect.center());QTest.qWait(50)
        QTest.mouseClick(combo.view().viewport(),Qt.LeftButton,pos=rect.center());self.app.processEvents()
        self.assertEqual(combo.currentIndex(),1);combo.close()

    def test_numeric_wheel_ignored_but_arrow_and_keyboard_work(self):
        spin=ClickDoubleSpinBox();spin.setStyleSheet(STYLE);spin.setRange(-20,20);spin.setDecimals(2);spin.setSingleStep(.1);spin.setValue(2);spin.resize(160,36);spin.show();spin.setFocus()
        wheel(spin,120);wheel(spin,-120);self.assertEqual(spin.value(),2)
        wheel(spin.lineEdit(),120);self.assertEqual(spin.value(),2)
        opt=QStyleOptionSpinBox();spin.initStyleOption(opt)
        rect=spin.style().subControlRect(QStyle.CC_SpinBox,opt,QStyle.SC_SpinBoxUp,spin)
        QTest.mouseClick(spin,Qt.LeftButton,pos=rect.center());self.assertAlmostEqual(spin.value(),2.1)
        spin.lineEdit().selectAll();QTest.keyClicks(spin.lineEdit(),'3.25');QTest.keyClick(spin.lineEdit(),Qt.Key_Return);self.assertAlmostEqual(spin.value(),3.25)
        spin.close()

    def test_every_ui_selector_uses_explicit_controls(self):
        window=ConsoleWindow(demo=True)
        self.assertEqual(len(window.findChildren(QComboBox)),4)
        self.assertTrue(all(isinstance(w,ClickComboBox) for w in window.findChildren(QComboBox)))
        self.assertEqual(len(window.findChildren(QDoubleSpinBox)),6)
        self.assertTrue(all(isinstance(w,ClickDoubleSpinBox) for w in window.findChildren(QDoubleSpinBox)))
        window.timer.stop();window.close()

    def test_confirmation_is_manual_and_does_not_send_a_goal(self):
        window=ConsoleWindow(demo=True);window.show();self.app.processEvents();sent=[];window.session.send=sent.append
        self.assertFalse(window.operator.isChecked());self.assertEqual(window.operator.objectName(),'operatorConfirmation')
        QTest.mouseClick(window.operator,Qt.LeftButton,pos=QPoint(12,window.operator.height()//2));self.assertTrue(window.operator.isChecked())
        self.assertFalse(any(m.get('op') in ('goal','start_task') for m in sent))
        QTest.mouseClick(window.operator,Qt.LeftButton,pos=QPoint(12,window.operator.height()//2));self.assertFalse(window.operator.isChecked())
        window.timer.stop();window.close()

if __name__=='__main__':unittest.main()
