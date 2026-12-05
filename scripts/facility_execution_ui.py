"""Execution-environment and manual-origin UI; no device or IPC ownership.

Changing a profile, recording an alignment, building a plan and rehearsing it
are read-only/offline operations. Physical preparation/execution is possible
only through explicit callbacks supplied by the host, with separate user clicks.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import time

from PySide6.QtCore import Qt, QPointF, QRectF, Signal, QSignalBlocker
from PySide6.QtGui import QColor, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QLabel, QPushButton, QComboBox, QDoubleSpinBox, QCheckBox, QPlainTextEdit)


def _dict(value):
    return value if isinstance(value, dict) else {}


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def _digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def _label(text=''):
    item=QLabel(text);item.setTextFormat(Qt.TextFormat.PlainText);item.setWordWrap(True)
    return item


def _spin(low, high, value, decimals=2, suffix=' m'):
    item=QDoubleSpinBox();item.setRange(low,high);item.setDecimals(decimals)
    item.setSingleStep(.05 if decimals==2 else 1.);item.setValue(value);item.setSuffix(suffix)
    item.setKeyboardTracking(False);return item


class LabAreaDiagram(QWidget):
    """Small spatial contract: doorway anchor, forward arrow and usable boundary."""
    def __init__(self,parent=None):
        super().__init__(parent);self.setMinimumHeight(180)
        self.profile={};self.reference=[0.,0.,0.];self.points=[]

    def set_context(self,profile,reference,points=None):
        self.profile=copy.deepcopy(profile);self.reference=list(reference)
        self.points=list(points or []);self.update()

    def paintEvent(self,event):
        painter=QPainter(self);painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.fillRect(self.rect(),QColor('#F9F3E8'))
        w=float(self.profile.get('width_m',3.));length=float(self.profile.get('length_m',8.))
        offset=float(self.profile.get('start_offset_m',.65));depth=float(self.profile.get('shelf_depth_m',.45))
        if not all(math.isfinite(v) and v>0 for v in (w,length,offset,depth)):
            painter.end();return
        width=max(60.,self.width()-80.);height=max(70.,self.height()-45.)
        scale=min(width/w,height/length)
        area=QRectF((self.width()-w*scale)/2,16,w*scale,length*scale)
        painter.setBrush(QColor('#F0E8DA'));painter.setPen(QPen(QColor('#7B8696'),1.5))
        painter.drawRect(area)
        side=self.profile.get('shelf_side','left')
        if side in ('left','right'):
            x=area.left() if side=='left' else area.right()-depth*scale
            shelf=QRectF(x,area.top()+.15*scale,depth*scale,max(0.,(length-.3)*scale))
            painter.fillRect(shelf,QColor('#AAB3C0'))
        def xy(local):
            return QPointF(area.center().x()-local[1]*scale,area.bottom()-(local[0]+offset)*scale)
        if self.points:
            c,s=math.cos(self.reference[2]),math.sin(self.reference[2]);previous=xy((0.,0.))
            painter.setPen(QPen(QColor('#3266A8'),2.))
            for point in self.points:
                if not isinstance(point,(list,tuple)) or len(point)<2 or not all(_finite(v) for v in point[:2]):continue
                dx,dy=point[0]-self.reference[0],point[1]-self.reference[1]
                current=xy((c*dx+s*dy,-s*dx+c*dy));painter.drawLine(previous,current);previous=current
        origin=xy((0.,0.));tip=QPointF(origin.x(),origin.y()-18.)
        painter.setPen(QPen(QColor('#CA0000'),2.));painter.drawLine(origin,tip)
        painter.setBrush(QColor('#CA0000'));painter.drawPolygon(QPolygonF([tip,QPointF(tip.x()-4,tip.y()+7),QPointF(tip.x()+4,tip.y()+7)]))
        painter.drawEllipse(origin,3.5,3.5)
        painter.setPen(QColor('#40352E'))
        painter.drawText(QRectF(0,area.bottom()+4,self.width(),20),Qt.AlignmentFlag.AlignCenter,'Start centre • face into the test area')
        painter.drawText(QRectF(3,16,60,25),Qt.AlignmentFlag.AlignLeft,f'{length:g} m')
        painter.drawText(QRectF(area.left(),0,area.width(),16),Qt.AlignmentFlag.AlignCenter,f'{w:g} m wide')
        painter.end()


class FacilityExecutionPanel(QWidget):
    changed=Signal();use_start_requested=Signal();align_requested=Signal()
    build_requested=Signal();review_requested=Signal();prepare_requested=Signal()
    execute_requested=Signal();stop_requested=Signal()

    def __init__(self,parent=None):
        super().__init__(parent);self.setObjectName('facilityExecutionPanel')
        self.setStyleSheet('''
            QWidget#facilityExecutionPanel {background:#F5EDDF;border-radius:9px;}
            QWidget#facilityExecutionPanel QLabel {color:#40352E;background:transparent;border:0;}
            QWidget#facilityExecutionPanel QDoubleSpinBox, QWidget#facilityExecutionPanel QComboBox {
                color:#40352E;background:#FFFEF4;border:1px solid #D9CBB5;border-radius:5px;min-height:28px;}
            QWidget#facilityExecutionPanel QComboBox QAbstractItemView {color:#F4EBDD;background:#252932;selection-background-color:#495F80;selection-color:#FFFFFF;}
            QWidget#facilityExecutionPanel QPlainTextEdit {color:#40352E;background:#FFFEF4;border:1px solid #D9CBB5;border-radius:5px;}
            QWidget#facilityExecutionPanel QPushButton#physicalExecute {color:#FFFFFF;background:#CA0000;}
            QWidget#facilityExecutionPanel QPushButton#physicalExecute:disabled {color:#A59687;background:#E8DFD1;}
        ''')
        layout=QVBoxLayout(self);layout.setContentsMargins(10,10,10,10);layout.setSpacing(7);layout.setAlignment(Qt.AlignmentFlag.AlignTop)
        title=_label('Execution Environment');title.setStyleSheet('font-size:15px;font-weight:600;');layout.addWidget(title)
        self.environment=QComboBox();self.environment.addItem('Laboratory validation','lab');self.environment.addItem('Real animal room','animalroom');layout.addWidget(self.environment)
        self.policy_note=_label();layout.addWidget(self.policy_note)
        self.dimensions=QWidget();grid=QGridLayout(self.dimensions);grid.setContentsMargins(0,0,0,0)
        self.width=_spin(1.2,20.,3.);self.length=_spin(2.,50.,8.);self.shelf_depth=_spin(.05,2.,.45)
        self.shelf_side=QComboBox()
        for label,key in (('Left shelf','left'),('Right shelf','right'),('No shelf','none')):self.shelf_side.addItem(label,key)
        for row,(caption,item) in enumerate((('Area width',self.width),('Area length',self.length),('Shelf side',self.shelf_side),('Shelf depth',self.shelf_depth))):
            grid.addWidget(_label(caption),row,0);grid.addWidget(item,row,1)
        layout.addWidget(self.dimensions)
        self.dimension_note=_label('3 × 8 m is a planning default. Enter measured usable dimensions before physical testing.')
        self.dimension_note.setStyleSheet('font-size:10px;color:#817466;');layout.addWidget(self.dimension_note)
        self.diagram=LabAreaDiagram();layout.addWidget(self.diagram)
        self.build_button=QPushButton('Build lab verification route');self.build_button.clicked.connect(self.build_requested);layout.addWidget(self.build_button)
        sub=_label('Starting point and direction');sub.setStyleSheet('font-weight:600;');layout.addWidget(sub)
        self.use_start_button=QPushButton('Use current plan / simulation start');self.use_start_button.clicked.connect(self.use_start_requested);layout.addWidget(self.use_start_button)
        reference=QGridLayout();self.ref_x=_spin(-10000,10000,0.);self.ref_y=_spin(-10000,10000,0.);self.ref_yaw=_spin(-180,180,0.,1,'°')
        for col,(caption,item) in enumerate((('Map X',self.ref_x),('Map Y',self.ref_y),('Heading',self.ref_yaw))):
            reference.addWidget(_label(caption),0,col);reference.addWidget(item,1,col)
        layout.addLayout(reference)
        self.anchor_note=_label('The marked point is the robot base centre. Heading is the body forward direction, not an individual wheel angle.')
        self.anchor_note.setStyleSheet('font-size:10px;color:#817466;');layout.addWidget(self.anchor_note)
        self.measured_pose=_label('Measured pose: waiting for fresh odometry');layout.addWidget(self.measured_pose)
        self.boundary_confirm=QCheckBox('Usable area and shelf clearance checked');layout.addWidget(self.boundary_confirm)
        self.operator_confirm=QCheckBox('Robot is at the matching point and heading');layout.addWidget(self.operator_confirm)
        self.align_button=QPushButton('Record starting alignment');self.align_button.clicked.connect(self.align_requested);layout.addWidget(self.align_button)
        self.alignment_label=_label('Starting alignment not recorded');layout.addWidget(self.alignment_label)
        self.modalities=_label();self.modalities.setStyleSheet('font-size:11px;color:#526B8D;');layout.addWidget(self.modalities)
        self.review_button=QPushButton('Rehearse execution strategy');self.review_button.clicked.connect(self.review_requested);layout.addWidget(self.review_button)
        self.review_text=QPlainTextEdit();self.review_text.setReadOnly(True);self.review_text.setFixedHeight(150);self.review_text.hide();layout.addWidget(self.review_text)
        self.prepare_button=QPushButton('Prepare physical preview');self.prepare_button.clicked.connect(self.prepare_requested);layout.addWidget(self.prepare_button)
        row=QHBoxLayout();self.execute_button=QPushButton('Execute reviewed task');self.execute_button.setObjectName('physicalExecute');self.execute_button.clicked.connect(self.execute_requested)
        self.stop_button=QPushButton('Stop task');self.stop_button.clicked.connect(self.stop_requested);row.addWidget(self.execute_button);row.addWidget(self.stop_button);layout.addLayout(row)
        self.status=_label('Offline preparation · no motion starts automatically');layout.addWidget(self.status)
        for item in (self.environment,self.shelf_side):item.currentIndexChanged.connect(self.changed)
        for item in (self.width,self.length,self.shelf_depth,self.ref_x,self.ref_y,self.ref_yaw):item.valueChanged.connect(self.changed)
        self.boundary_confirm.toggled.connect(self.changed)

    def reference_pose(self):
        return [self.ref_x.value(),self.ref_y.value(),math.radians(self.ref_yaw.value())]

    def set_reference(self,pose):
        blockers=[QSignalBlocker(item) for item in (self.ref_x,self.ref_y,self.ref_yaw)]
        self.ref_x.setValue(pose[0]);self.ref_y.setValue(pose[1]);self.ref_yaw.setValue(math.degrees(math.remainder(pose[2],2*math.pi)))
        del blockers


class FacilityExecutionController:
    """UI controller with explicitly injected physical boundary, disabled by default.

    ``plan_ready(plan)`` loads a generated offline lab plan in the host.
    Optional ``prepare(context)``, ``execute(context)`` and ``stop()`` callbacks
    belong to the host execution adapter. ``set_runtime_state`` supplies their
    current readiness. No callback is invoked during construction/refresh.
    """
    def __init__(self,workspace,*,callbacks=None,core=None,clock_ns=None):
        self.workspace=workspace;self.callbacks=dict(callbacks or {});self.core=core
        self.clock_ns=clock_ns or time.monotonic_ns;self.panel=FacilityExecutionPanel()
        self.alignment=None;self.review=None;self.local_plan=None;self.review_identity=None
        self.closed=False;self.pending=False;self.generation=0;self.runtime={};self.execution_submitted=False
        self._profile_key=None;self._profile_value=None;self._profile_extra={}
        self._last_scene=getattr(workspace,'scenario',None);self._last_plan_hash=None;self._last_odom_identity=None
        self.panel.changed.connect(self._settings_changed);self.panel.operator_confirm.toggled.connect(lambda:self.refresh())
        self.panel.use_start_requested.connect(self.use_current_start);self.panel.align_requested.connect(self.record_alignment)
        self.panel.build_requested.connect(self.build_lab_route);self.panel.review_requested.connect(self.rehearse)
        self.panel.prepare_requested.connect(self.prepare_physical);self.panel.execute_requested.connect(self.execute_physical)
        self.panel.stop_requested.connect(self.stop_physical)
        self.use_current_start(initial=True);self.refresh()

    def _core(self):
        if self.core is not None:return self.core
        import facility_execution
        return facility_execution

    def profile(self):
        overrides=dict(self._profile_extra,width_m=self.panel.width.value(),length_m=self.panel.length.value(),
                       shelf_side=self.panel.shelf_side.currentData(),shelf_depth_m=self.panel.shelf_depth.value())
        key=(self.panel.environment.currentData(),tuple(overrides.items()))
        if key!=self._profile_key:
            self._profile_value=self._core().load_profile(key[0],overrides);self._profile_key=key
        return copy.deepcopy(self._profile_value)

    def reference_pose(self):return self.panel.reference_pose()

    def set_profile(self,profile,*,reference=None):
        """Load display settings without accepting a saved physical alignment."""
        if self.runtime.get('active') is True or self.execution_submitted:
            raise ValueError('Finish or stop the current physical task before changing its environment')
        profile=self._core().validate_profile(profile)
        fields=(self.panel.environment,self.panel.width,self.panel.length,self.panel.shelf_side,self.panel.shelf_depth,self.panel.boundary_confirm)
        blockers=[QSignalBlocker(item) for item in fields]
        self.panel.environment.setCurrentIndex(self.panel.environment.findData(profile['profile_id']))
        self.panel.width.setValue(profile['width_m']);self.panel.length.setValue(profile['length_m'])
        self.panel.shelf_side.setCurrentIndex(self.panel.shelf_side.findData(profile['shelf_side']))
        self.panel.shelf_depth.setValue(profile['shelf_depth_m']);self.panel.boundary_confirm.setChecked(False)
        if reference is not None:self.panel.set_reference(reference)
        del blockers
        self._profile_extra={key:profile[key] for key in ('start_offset_m','clearance_m','speed_m_s','gesture_enabled')}
        self._profile_key=None;self.local_plan=None
        self.invalidate('Environment settings loaded. Physical boundary and starting alignment require new confirmation.')

    def _snapshot(self):return copy.deepcopy(_dict(getattr(self.workspace,'measured_snapshot',None)))

    def _observation(self,snapshot=None):
        snapshot=_dict(getattr(self.workspace,'measured_snapshot',None)) if snapshot is None else snapshot;base=_dict(snapshot.get('base_pose'))
        stamp=base.get('source_stamp_ns');xyz=base.get('xyz');yaw=base.get('yaw_rad');identity=base.get('identity')
        if not _finite(yaw):
            q=base.get('quaternion_wxyz')
            if isinstance(q,(list,tuple)) and len(q)==4 and all(_finite(v) for v in q):yaw=math.atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]*q[2]+q[3]*q[3]))
        fresh=base.get('valid') is True and _finite(stamp) and 0<=self.clock_ns()-stamp<=500_000_000
        ok=fresh and isinstance(xyz,(list,tuple)) and len(xyz)==3 and all(_finite(v) for v in xyz) and _finite(yaw)
        valid_identity=isinstance(identity,dict) and all(isinstance(identity.get(k),str) and identity[k] for k in ('boot_id','session_id','calibration_id'))
        return {'valid':bool(ok and valid_identity),'pose':[*xyz[:2],yaw] if ok else None,'identity':copy.deepcopy(identity) if valid_identity else None}

    def _plan(self):return getattr(self.workspace,'plan',None) or self.local_plan

    def _identity(self):
        plan=_dict(self._plan());obs=self._observation()
        return {'profile':_digest(self.profile()),'reference':self.reference_pose(),
                'scenario':getattr(self.workspace,'scenario',None),'plan_hash':plan.get('plan_hash'),
                'alignment':_dict(self.alignment).get('alignment_hash'), 'odometry_identity':obs['identity']}

    def context(self):
        return dict(profile=self.profile(),reference_pose=self.reference_pose(),alignment=copy.deepcopy(self.alignment),
                    plan=copy.deepcopy(self._plan()),task=copy.deepcopy(_dict(self.review).get('task')),
                    rehearsal=copy.deepcopy(_dict(self.review).get('rehearsal')),
                    snapshot=self._snapshot(),boundary_confirmed=self.panel.boundary_confirm.isChecked(),
                    operator_confirmed=self.panel.operator_confirm.isChecked())

    def invalidate(self,reason='Context changed; review the task again.',*,clear_alignment=True):
        self.generation+=1;self.review=None;self.review_identity=None
        # An unexpected scene/plan change must not erase the host-owned stop
        # controls or turn an uncertain submission into an apparently idle UI.
        if not (self.runtime.get('active') is True or self.execution_submitted):self.runtime={}
        if clear_alignment:
            self.alignment=None;self.panel.operator_confirm.setChecked(False)
            self.panel.alignment_label.setText('Starting alignment not recorded')
        self.panel.status.setText(reason);self.panel.review_text.hide();self.refresh(check_identity=False)

    def _settings_changed(self):
        if self._profile_key is not None and self._profile_key[0]!=self.panel.environment.currentData():self._profile_extra={}
        self.local_plan=None;self.invalidate('Environment or reference changed. Rebuild/review before physical preparation.')

    def use_current_start(self,initial=False):
        plan=_dict(getattr(self.workspace,'plan',None));pose=plan.get('start_pose_xyyaw')
        if not (isinstance(pose,(list,tuple)) and len(pose)==3 and all(_finite(v) for v in pose)):
            frame=getattr(self.workspace,'execution_frame',None)
            if not frame and getattr(self.workspace,'pose',None) is not None:frame=self.workspace.pose.frame()
            base=_dict(_dict(frame).get('base_pose'));xyz=base.get('xyz');q=base.get('quaternion_wxyz')
            if isinstance(xyz,(list,tuple)) and len(xyz)==3 and isinstance(q,(list,tuple)) and len(q)==4:
                pose=[xyz[0],xyz[1],math.atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]*q[2]+q[3]*q[3]))]
        if isinstance(pose,(list,tuple)) and len(pose)==3 and all(_finite(v) for v in pose):self.panel.set_reference(pose)
        if not initial:self.invalidate('Simulation reference selected. Physically match the marked point and body heading before recording alignment.')

    def _job(self,work,ready):
        if self.closed or self.pending or self.runtime.get('active') is True:return
        self.pending=True;self.generation+=1;generation=self.generation;self.refresh()
        def compute():
            try:return {'value':work()}
            except Exception as exc:return {'error':str(exc)[:1200]}
        def finish(result):
            self.pending=False
            if self.closed:return
            if generation!=self.generation:self.refresh();return
            if 'error' in result:self.panel.status.setText(result['error'])
            else:
                try:ready(result['value'])
                except Exception as exc:self.panel.status.setText(str(exc)[:1200])
            self.refresh()
        if hasattr(self.workspace,'_job'):self.workspace._job(compute,finish)
        else:finish(compute())

    def build_lab_route(self):
        if self.panel.environment.currentData()!='lab':return
        context=self.context();self.invalidate('Building the lab route without physical output.',clear_alignment=False)
        def ready(plan):
            self.local_plan=copy.deepcopy(plan);self._last_plan_hash=_dict(plan).get('plan_hash')
            callback=self.callbacks.get('plan_ready')
            if callback:callback(plan)
            self.panel.status.setText('Lab route created. Rehearse it, then confirm the physical starting point and heading.')
        self._job(lambda:self._core().make_lab_plan(context['profile'],context['reference_pose']),ready)

    def record_alignment(self):
        if self.closed or self.pending or self.runtime.get('active') is True or self.execution_submitted:return
        if not self.panel.operator_confirm.isChecked() or not self.panel.boundary_confirm.isChecked():
            self.panel.status.setText('Confirm the physical starting point, body heading and usable area first.');return
        context=self.context()
        try:
            result=self._core().make_alignment(context['profile'],context['reference_pose'],context['snapshot'],
                    operator_confirmed=True,boundary_confirmed=True,now_ns=self.clock_ns())
            self.review=None;self.review_identity=None;self.runtime={};self.alignment=result
            self._last_odom_identity=self._observation()['identity'];self.panel.review_text.hide()
            self.panel.alignment_label.setText('Manual starting alignment recorded · current odometry session only')
            self.panel.status.setText('Origin and heading recorded. This establishes the initial correspondence; odometry drift remains observable.')
        except Exception as exc:self.panel.status.setText(str(exc)[:1200])
        self.refresh()

    def rehearse(self):
        context=self.context()
        if not isinstance(context['plan'],dict):self.panel.status.setText('Build or select a plan before rehearsing.');return
        identity=self._identity()
        def work():
            task=self._core().build_execution_task(context['plan'],context['profile'],context['alignment'])
            return {'task':task,'rehearsal':self._core().rehearsal(task)}
        def ready(result):
            if self._identity()!=identity:self.panel.status.setText('Context changed during rehearsal; request it again.');return
            self.review=result;self.review_identity=identity;self.panel.review_text.setPlainText(self._review_text(result));self.panel.review_text.show()
            self.panel.status.setText('Strategy rehearsal complete. No physical motion was requested.')
        self._job(work,ready)

    @staticmethod
    def _review_text(value):
        task=_dict(value.get('task'));report=_dict(value.get('rehearsal'))
        rows=['Task steps:']
        for index,step in enumerate(task.get('operations',task.get('steps',[]))[:32]):
            row=_dict(step);kind=row.get('type') or row.get('kind') or row.get('operation') or 'task'
            label=row.get('title') or row.get('target_id') or row.get('description') or ''
            rows.append(f'{index+1}. {kind}'+(' · '+str(label) if label else ''))
        for key in ('warnings','blockers','missing_requirements'):
            values=report.get(key,task.get(key,[]))
            if isinstance(values,list):rows.extend(str(item)[:300] for item in values[:12])
        rows.append('Rehearsal evidence only · physical completion has not been observed.')
        return '\n'.join(rows)

    def set_runtime_state(self,state):
        self.runtime=copy.deepcopy(_dict(state))
        if self.runtime.get('stop_confirmed') is True:self.execution_submitted=False
        if isinstance(self.runtime.get('message'),str):self.panel.status.setText(self.runtime['message'][:1200])
        self.refresh()

    def _review_current(self):
        try:return self.review is not None and self.review_identity==self._identity()
        except (ValueError,TypeError,KeyError):return False

    def prepare_physical(self):
        callback=self.callbacks.get('prepare')
        if not callback or not self._review_current() or self.alignment is None or self.runtime.get('can_prepare') is not True:return
        try:callback(self.context())
        except Exception as exc:self.panel.status.setText(str(exc)[:1200])
        self.refresh()

    def execute_physical(self):
        callback=self.callbacks.get('execute')
        if not callback or not self._review_current() or self.alignment is None or self.execution_submitted or self.runtime.get('can_execute') is not True:return
        if not self._observation()['valid']:self.panel.status.setText('Fresh odometry is required before execution.');return
        self.execution_submitted=True;self.refresh()
        try:callback(self.context())
        except Exception as exc:
            # A callback may have submitted before raising; retain the no-repeat
            # latch until the host explicitly reports stopped.
            self.panel.status.setText('Execution status needs confirmation: '+str(exc)[:1000])

    def stop_physical(self):
        callback=self.callbacks.get('stop')
        if callback and (self.runtime.get('active') is True or self.execution_submitted):
            try:callback()
            except Exception as exc:self.panel.status.setText(str(exc)[:1200])

    def refresh(self,*,check_identity=True):
        if self.closed:return
        scene=getattr(self.workspace,'scenario',None);plan=_dict(self._plan());plan_hash=plan.get('plan_hash');obs=self._observation()
        if check_identity and scene!=self._last_scene:
            self._last_scene=scene;self.invalidate('Scene changed. Record the matching physical start again.');return
        if check_identity and self.alignment is not None and obs['identity']!=self._last_odom_identity and obs['identity'] is not None:
            self._last_odom_identity=obs['identity'];self.invalidate('Odometry session changed. The previous starting alignment is no longer usable.');return
        if check_identity and self._last_plan_hash is not None and plan_hash!=self._last_plan_hash:
            self._last_plan_hash=plan_hash;self.invalidate('Plan changed. Rehearse the new task before preparing execution.',clear_alignment=False);return
        self._last_plan_hash=plan_hash
        lab=self.panel.environment.currentData()=='lab';active=self.runtime.get('active') is True or self.execution_submitted
        available=not self.pending and not getattr(self.workspace,'busy',False) and not active
        self.panel.setVisible(bool(getattr(self.workspace,'active',True)))
        self.panel.dimensions.setVisible(lab);self.panel.dimension_note.setVisible(lab);self.panel.diagram.setVisible(lab)
        self.panel.build_button.setVisible(lab);self.panel.build_button.setEnabled(available)
        for item in (self.panel.environment,self.panel.dimensions,self.panel.ref_x,self.panel.ref_y,self.panel.ref_yaw,self.panel.use_start_button,self.panel.boundary_confirm,self.panel.operator_confirm):item.setEnabled(available)
        self.panel.policy_note.setText('Validate movement, obstacle response and task interaction with shelves and equipment.' if lab else 'Real animal-room preparation requires surveyed map alignment and verified localization.')
        self.panel.modalities.setText('Decision inputs: odometry and valid ranges.\nRGB / thermal: record and display; no animal inference.\nDepth / IMU: auxiliary evidence with freshness and calibration labels.' if lab else 'Decision inputs must match the real room and verified sensing.\nAnimal observations, doors and lighting require field validation.')
        if obs['valid']:
            x,y,yaw=obs['pose'];self.panel.measured_pose.setText(f'Measured odom: X {x:.3f} m · Y {y:.3f} m · heading {math.degrees(yaw):.1f}°')
        else:self.panel.measured_pose.setText('Measured pose unavailable or stale · alignment cannot be recorded')
        self.panel.align_button.setEnabled(available and lab and obs['valid'] and self.panel.operator_confirm.isChecked() and self.panel.boundary_confirm.isChecked())
        self.panel.review_button.setEnabled(available and bool(plan))
        current=self._review_current();ready=current and self.alignment is not None and obs['valid'] and available
        self.panel.prepare_button.setEnabled(ready and callable(self.callbacks.get('prepare')) and self.runtime.get('can_prepare') is True)
        self.panel.execute_button.setEnabled(ready and callable(self.callbacks.get('execute')) and self.runtime.get('can_execute') is True)
        self.panel.stop_button.setEnabled(callable(self.callbacks.get('stop')) and active)
        if not callable(self.callbacks.get('execute')):
            self.panel.execute_button.setToolTip('Physical output is disconnected in this session. Offline preparation remains available.')
        try:self.panel.diagram.set_context(self.profile(),self.reference_pose(),plan.get('waypoints_xy_m',[]))
        except (ValueError,TypeError,KeyError):pass

    def close(self):
        self.closed=True;self.generation+=1;self.review=None;self.review_identity=None
        self.panel.prepare_button.setEnabled(False);self.panel.execute_button.setEnabled(False)
