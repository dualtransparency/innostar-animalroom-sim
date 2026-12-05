"""Display quality and metric projection, without Qt, GL, devices or ROS."""
import copy
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
from twin_dashboard import (arm_feedback_summary,grid_indices,grid_step,invalid_display_snapshot,
    lift_summary,pixel_to_world,plot_transform,range_summary,world_to_pixel,forward_trial_preview_plan,trial_result_summary,historical_trial_result,
    plan_readiness_display,control_message,range_policy_display,route_speed_display,motion_recovery_feedback,
    upper_body_warning_display)
from twin_motion_plan import validate_plan


class DashboardDisplayTests(unittest.TestCase):
    def test_steering_settling_is_an_active_task_not_a_terminal_failure(self):
        for stage in ('steering_settling','local_recovery_steering_settling'):
            view={'connected':True,'can_execute':False,'state':{
                'phase':'running','stage':stage,'request_id':'in-progress'}}
            display=plan_readiness_display(view)
            self.assertIn('等待轮组稳定后继续',display['execution'])
            self.assertNotIn('已中止',display['execution'])
            self.assertFalse(display['ready'])

    def test_route_arrival_abort_names_actual_reason_in_idle_summary(self):
        view={'connected':True,'stop_confirmed':True,'state':{'stage':'idle','last_execution':{
            'phase':'aborted','stop_confirmed':True,'result':{'error':'stopped_outside_target_tolerance'}}}}
        display=motion_recovery_feedback(view,'')
        self.assertIn('到点误差',display['summary'])
        self.assertNotIn('请查看执行详情',display['summary'])
        self.assertNotIn('障碍',display['notice'])

    def test_local_prepare_error_overrides_an_old_checked_preview(self):
        view={'connected':True,'can_execute':True,'preview_checked':True,
              'program':{'plan_hash':'cached'},'state':{'stage':'ready'}}
        display=plan_readiness_display(view,'准备未完成：机器人已离开旧路线起点')
        self.assertFalse(display['ready'])
        self.assertIn('准备未完成',display['preview'])
        self.assertIn('旧路线起点',display['blockers'][0])

    def test_start_pose_advisory_does_not_block_or_authorize_execution(self):
        view={'connected':True,'can_execute':True,'state':{'stage':'ready'},
              'prepared':{'eligible':True,'warnings':[{'code':'arm_start_advisory','message':'右肘从实测15.8°起步'}]}}
        before=copy.deepcopy(view);warning=upper_body_warning_display(view)
        self.assertIn('起始肘角',warning['summary']);self.assertIn('15.8°',warning['details'][0])
        self.assertTrue(plan_readiness_display(view)['ready']);self.assertEqual(view,before)
        view['can_execute']=False
        self.assertFalse(plan_readiness_display(view)['ready'])

    def test_prepared_base_only_plan_is_explicit_but_never_hides_blockers(self):
        view={'connected':True,'can_execute':True,'state':{'stage':'ready'},'blockers':[],
              'program':{'needs_arms':False,'needs_hands':False},
              'prepared':{'upper_body_skipped':True,'warnings':[{'code':'upper_body_skipped','message':'肩腕姿态不在已确认范围，略过臂手'}]}}
        warning=upper_body_warning_display(view)
        self.assertIn('仅执行底盘',warning['summary']);self.assertIn('不会自动执行',''.join(warning['details']))
        self.assertTrue(plan_readiness_display(view)['ready'])
        view['blockers']=[{'code':'wheel_fault','message':'轮组故障'}]
        readiness=plan_readiness_display(view)
        self.assertFalse(readiness['ready']);self.assertEqual(readiness['blockers'],['轮组故障'])

    def test_runtime_upper_body_degradation_preserves_task_status(self):
        view={'connected':True,'can_execute':False,'state':{'phase':'running','request_id':'active',
              'stage':'limbs_degrading','upper_body_warning':'Speed: can0:1','upper_body_skipped':True}}
        warning=upper_body_warning_display(view);ready=plan_readiness_display(view)
        self.assertIn('暂停',warning['summary']);self.assertIn('确认失败仍停止',''.join(warning['details']))
        self.assertIn('左臂 J1',warning['details'][0]);self.assertIn('任务保留',ready['execution'])
        self.assertFalse(ready['ready']);self.assertNotIn('已中止',ready['execution'])
        view['state']['stage']='base_only_continuing'
        self.assertIn('仅继续底盘',upper_body_warning_display(view)['summary'])
        self.assertIn('仅底盘继续',plan_readiness_display(view)['execution'])
        view['state']['stage']='obstacle_paused'
        self.assertIn('障碍',plan_readiness_display(view)['execution'])

    def test_historical_or_disconnected_warnings_are_not_current_admission(self):
        view={'connected':True,'state':{'phase':'aborted','stage':'idle',
              'upper_body_warning':'Speed: can0:1','upper_body_skipped':True,
              'last_execution':{'result':{'warnings':[{'message':'旧异常'}]}}},'prepared':{'eligible':True,'warnings':[]}}
        empty={'summary':'','details':[],'scope':None}
        self.assertEqual(upper_body_warning_display(view),empty)
        view.update(connected=False,prepared={'upper_body_skipped':True,'warnings':[{'message':'缓存警告'}]})
        self.assertEqual(upper_body_warning_display(view),empty)

    def test_partial_completion_is_labeled_for_either_completed_flag(self):
        for completed in (True,False):
            result={'completed':completed,'base_completed':True,'upper_body_completed':False,
                    'upper_body_skipped':True,'stop_confirmed':True}
            self.assertEqual(trial_result_summary(result),'底盘路线完成，臂手表达已中断/略过；四轮停车已确认')
            result['stop_confirmed']=False
            self.assertIn('停车仍待确认',trial_result_summary(result))
            result['error']='轮组停止未确认'
            self.assertIn('异常：轮组停止未确认',trial_result_summary(result))

    def test_partial_completion_history_is_explicit_and_cleared_by_new_prepare(self):
        result={'completed':True,'base_completed':True,'upper_body_skipped':True,'stop_confirmed':True}
        view={'connected':True,'stop_confirmed':True,'state':{'stage':'idle','last_execution':{
            'phase':'finished','stop_confirmed':True,'result':result}}}
        display=motion_recovery_feedback(view,'')
        self.assertIn('上次底盘路线',display['summary']);self.assertIn('臂手表达已中断/略过',display['summary'])
        view['prepared']={'eligible':True,'warnings':[]}
        self.assertEqual(motion_recovery_feedback(view,'')['summary'],'')

    def test_missed_terminal_clears_waiting_message_and_explains_previous_abort(self):
        view={'connected':True,'stop_confirmed':True,'state':{'stage':'idle','last_execution':{
            'phase':'aborted','stop_confirmed':True,'result':{'error':'arms stopped: Speed: can0:1'}}}}
        for message in ('停止请求已提交 · 等待确认','执行请求已提交 · 等待仲裁确认'):
            display=motion_recovery_feedback(view,message)
            self.assertEqual(display['local_message'],'')
            self.assertIn('上次计划已中止并停稳',display['notice'])
            self.assertIn('左臂 J1',display['notice']);self.assertIn('Speed: can0:1',display['notice'])
            self.assertIn('从当前位置重新出发',display['notice'])
        self.assertEqual(control_message(control_message('arms stopped: Speed: can0:1')),control_message('arms stopped: Speed: can0:1'))
        self.assertIn('右臂 J4',control_message('arms stopped: Speed: can1:4'))

    def test_previous_abort_is_not_a_current_prepare_failure_or_execution_blocker(self):
        view={'connected':True,'stop_confirmed':True,'can_execute':True,'state':{'stage':'ready','last_execution':{
            'phase':'aborted','stop_confirmed':True,'result':{'error':'arms stopped: Speed: can0:1'}}}}
        display=motion_recovery_feedback(view,'整段关键帧已采样校验')
        self.assertEqual(display['notice'],'');self.assertEqual(display['local_message'],'整段关键帧已采样校验')
        self.assertTrue(plan_readiness_display(view)['ready'])
        view['state']['stage']='idle'
        self.assertEqual(motion_recovery_feedback(view,'准备未完成：路线起点已变化')['local_message'],'准备未完成：路线起点已变化')

    def test_unknown_stop_or_disconnection_keeps_waiting_and_never_claims_stopped(self):
        for connected,stopped in ((False,True),(True,False),(False,False)):
            view={'connected':connected,'stop_confirmed':stopped,'state':{'stage':'idle','last_execution':{
                'phase':'aborted','stop_confirmed':True,'result':{'error':'arms stopped: Speed: can0:1'}}}}
            display=motion_recovery_feedback(view,'停止请求已提交')
            self.assertEqual(display,{'local_message':'停止请求已提交','notice':'','summary':''})

    def test_new_blocked_preparation_takes_priority_over_previous_abort(self):
        view={'connected':True,'stop_confirmed':True,'state':{'stage':'idle','last_execution':{
            'phase':'aborted','stop_confirmed':True,'result':{'error':'arms stopped: Speed: can0:1'}}}}
        blockers=[{'code':'arm_pose','message':'右臂 J4 当前 15.8°，超出起始姿态范围'}]
        view.update(prepared={'eligible':False,'blockers':blockers},blockers=blockers)
        display=motion_recovery_feedback(view,'整段关键帧已采样校验')
        self.assertEqual(display['summary'],'');self.assertEqual(display['notice'],'')
        self.assertIn('右臂 J4',plan_readiness_display(view)['blockers'][0])
        view.pop('prepared');view['prepare_error']='当前路线无法编译'
        self.assertEqual(motion_recovery_feedback(view,'')['summary'],'')

    def test_requested_compiled_dynamic_and_measured_speed_are_distinct(self):
        view={'connected':True,'program':{'segments':[{'base_type':'translate','speed_limit_m_s':.3},{'base_type':'rotate','speed_limit_m_s':.05}],
              'limits':{'command_wheel_speed_m_s':.5}},'state':{'phase':'running','stage':'running','request_id':'active',
              'tracking':{'speed_limit_m_s':.3,'effective_speed_limit_m_s':.1,'measured_progress_speed':.07}}}
        proposal={'motion':{'type':'waypoints','speed_m_s':.5}};before=copy.deepcopy(view)
        info=route_speed_display(view,proposal)
        self.assertEqual(info,{'requested_limit_m_s':.5,'compiled_translation_limit_m_s':.3,'effective_limit_m_s':.1,'measured_axis_speed_m_s':.07})
        self.assertEqual(view,before)
        view['connected']=False;info=route_speed_display(view,proposal)
        self.assertIsNone(info['effective_limit_m_s']);self.assertIsNone(info['measured_axis_speed_m_s'])

    def test_rotation_plan_does_not_claim_half_metre_per_second_translation(self):
        view={'connected':True,'program':{'segments':[{'base_type':'rotate','speed_limit_m_s':.05}],'limits':{'command_wheel_speed_m_s':.5}}}
        self.assertIsNone(route_speed_display(view)['compiled_translation_limit_m_s'])

    def test_obstacle_pause_resume_hold_preserve_task_in_display(self):
        view={'connected':True,'can_execute':False,'state':{'phase':'running','request_id':'active'}}
        for stage,label in [('obstacle_paused','任务保留'),('obstacle_resuming','正在恢复原路线'),('obstacle_held','保持等待')]:
            view['state']['stage']=stage;display=plan_readiness_display(view)
            self.assertIn(label,display['execution']);self.assertNotIn('中止',display['execution'])
        self.assertIn('任务保持',control_message('obstacle_pause_timeout'))
        self.assertNotIn('_pause',control_message('five_near_samples_pause'))

    def test_skip_invalid_policy_describes_effect_without_changing_feedback_or_gates(self):
        view={'connected':True,'state':{'range_policy':'skip_invalid'},'can_execute':False,
              'prepared':{'range_policy':'required'},'blockers':[{'code':'motor_fault'}],
              'telemetry':{'valid':False}}
        before=copy.deepcopy(view);display=range_policy_display(view)
        self.assertEqual(display['policy'],'skip_invalid')
        self.assertIn('忽略无效样本',display['summary'])
        self.assertIn('不因此阻断、暂停或中止路线',display['details'])
        self.assertIn('5 次新鲜有效读数低于 20 cm',display['details'])
        self.assertIn('不代表完整避障',display['details'])
        self.assertIn('0.10 m/s',display['details']);self.assertIn('此票据未启用主动侧绕',display['details'])
        self.assertNotIn('1 秒',display['details']);self.assertEqual(view,before)

    def test_hash_bound_recovery_route_is_described_as_active_avoidance(self):
        display=range_policy_display({'connected':True,'state':{'range_policy':'skip_invalid'},
            'prepared':{'program':{'reference':{'local_recovery_policy':{'version':1}}}}})
        self.assertIn('已授权低速局部避障',display['summary'])
        self.assertIn('新方向必须有新鲜测距',display['details'])
        self.assertNotIn('未启用主动侧绕',display['details'])

    def test_range_policy_falls_back_to_prepared_then_compatible_required(self):
        self.assertEqual(range_policy_display({'connected':True,'prepared':{'range_policy':'skip_invalid'}})['policy'],'skip_invalid')
        self.assertEqual(range_policy_display({'connected':True,'state':{'obstacle_guard':{'missing_range_policy':'skip_invalid'}}})['policy'],'skip_invalid')
        display=range_policy_display({'connected':True})
        self.assertEqual(display['policy'],'required');self.assertIn('缺测达 1 秒',display['details'])

    def test_disconnected_cached_range_policy_is_not_labeled_current(self):
        display=range_policy_display({'connected':False,'state':{'range_policy':'skip_invalid'}})
        self.assertIsNone(display['policy']);self.assertIn('等待后台确认',display['summary'])

    def blocked_preview(self):
        return {'connected':True,'can_execute':False,'preview_checked':True,
                'program':{'segments':[{'duration_s':3.}]},'prepared':{'eligible':False},
                'state':{'phase':'idle','stage':'ready'},
                'blockers':[{'code':'range_feedback','message':'巡游测距反馈未就绪：range_feedback_transient；通道：right,left'}]}

    def test_model_preview_and_real_execution_have_distinct_readiness(self):
        view=self.blocked_preview();before=copy.deepcopy(view);display=plan_readiness_display(view)
        self.assertIn('已校验并显示',display['preview'])
        self.assertIn('真机执行未就绪',display['execution'])
        self.assertEqual(display['blockers'],['右侧、左侧测距反馈无效或过期。'])
        self.assertFalse(display['ready']);self.assertEqual(view,before)
        self.assertIn('碰撞与动力学未验证',display['model_capability'])
        self.assertNotIn('碰撞',''.join(display['blockers']))
        self.assertNotIn('手臂',''.join(display['blockers']))

    def test_preparation_range_failure_does_not_claim_robot_stopped_or_aborted(self):
        display=plan_readiness_display(self.blocked_preview())
        self.assertNotIn('已停车',''.join(display['blockers']))
        self.assertNotIn('中止',''.join(display['blockers']))
        self.assertNotIn('停车',control_message('range_feedback_transient'))
        self.assertNotIn('中止',control_message('range_feedback_timeout'))

    def test_all_hardware_blockers_are_retained_for_scrollable_display(self):
        view=self.blocked_preview()
        view['blockers']=[{'code':str(i),'message':'阻断 '+str(i)} for i in range(8)]
        display=plan_readiness_display(view)
        self.assertEqual(len(display['blockers']),8)
        self.assertEqual(display['blockers'][-1],'阻断 7')

    def test_disconnected_cached_preview_is_not_presented_as_current_success(self):
        view=self.blocked_preview();view['connected']=False
        display=plan_readiness_display(view)
        self.assertIn('接口断连',display['preview'])
        self.assertNotIn('已校验',display['preview'])
        self.assertNotIn('右侧',''.join(display['blockers']))

    def test_local_preview_rejection_cannot_look_ready(self):
        view=self.blocked_preview();view.update(blockers=[],can_execute=True)
        display=plan_readiness_display(view,'本地预览拒绝：模型关节缺失')
        self.assertIn('未通过',display['preview']);self.assertFalse(display['ready'])
        self.assertIn('模型关节缺失',display['blockers'][0])

    def test_running_waiting_and_stopping_are_not_new_execution_admission_failures(self):
        view=self.blocked_preview();view['blockers']=[]
        for stage,text in [('running','执行中'),('range_wait','暂停等待'),('stopping','正在停止')]:
            view['state']={'phase':'running','stage':stage,'request_id':'running-request'}
            display=plan_readiness_display(view)
            self.assertIn(text,display['execution']);self.assertNotIn('未就绪',display['execution'])
        self.assertNotIn('碰撞',''.join(display['blockers']))

    def test_readiness_is_not_automatic_execution(self):
        view=self.blocked_preview();view.update(blockers=[],can_execute=True)
        display=plan_readiness_display(view)
        self.assertTrue(display['ready']);self.assertIn('等待明确点击执行',display['execution'])

    def test_latched_fault_takes_priority_over_retained_running_phase(self):
        view=self.blocked_preview();view['blockers']=[]
        view['state']={'phase':'preparing','stage':'fault_latched','request_id':'old',
                       'fault_latched':True,'reason':'轮组停车尚未确认'}
        display=plan_readiness_display(view)
        self.assertIn('故障保持',display['execution'])
        self.assertEqual(display['blockers'],['轮组停车尚未确认'])

    def terminal_records(self):
        state={'schema_version':1,'kind':'gui_base_trial_v1','boot_id':'boot','session_id':'session','request_id':'request',
               'phase':'finished','stage':'terminal','stop_confirmed':True,'can_execute':False,'monotonic_s':10.,
               'result':{'completed':True,'stop_confirmed':True},'distance_control':{'progress_m':.199502}}
        owned={'action':'execute_once','boot_id':'boot','session_id':'session','request_id':'request'}
        inputs={'schema_version':1,'kind':'gui_base_trial_input_v1','boot_id':'boot','session_id':'session','request_id':'request',
                'monotonic_s':11.,'active':False,'awaiting_terminal':False,'execution_enabled':False}
        return state,owned,inputs

    def test_matching_expired_terminal_is_history_not_execution_permission(self):
        state,owned,inputs=self.terminal_records()
        history=historical_trial_result(state,owned,{},boot_id='boot',now=11.)
        self.assertEqual(history['title'],'本次已完成 · 执行接口已结束')
        self.assertAlmostEqual(history['progress_m'],.199502)
        self.assertNotIn('can_execute',history)
        self.assertIs(state['can_execute'],False)

    def test_reopened_window_history_requires_matching_fresh_idle_input(self):
        state,owned,inputs=self.terminal_records()
        history=historical_trial_result(state,None,inputs,boot_id='boot',now=11.)
        self.assertIn('上次试走结果（非实时）',history['title'])
        for invalid in ({'request_id':'other'},{'session_id':'other'},{'boot_id':'old'},{'active':True},
                        {'awaiting_terminal':True},{'execution_enabled':True},{'monotonic_s':10.}):
            candidate=dict(inputs,**invalid)
            self.assertIsNone(historical_trial_result(state,None,candidate,boot_id='boot',now=11.),invalid)

    def test_running_stale_wrong_identity_or_fault_cannot_be_completed_history(self):
        state,owned,inputs=self.terminal_records()
        for invalid in ({'phase':'running'},{'stage':'ready'},{'boot_id':'old'},
                        {'request_id':'other'},{'stop_confirmed':False},{'can_execute':True},
                        {'fault_latched':True},{'recovery_required':True},
                        {'result':{'fault_latched':True}},{'result':{'recovery_required':True}},
                        {'monotonic_s':12.}):
            candidate=dict(state,**invalid)
            self.assertIsNone(historical_trial_result(candidate,owned,inputs,boot_id='boot',now=11.),invalid)
        state.update(phase='aborted',result={'error':'operator stop','stop_confirmed':True})
        self.assertIn('已中止',historical_trial_result(state,owned,inputs,boot_id='boot',now=11.)['title'])

    def test_fixed_trial_preview_only_has_forward_20cm_and_no_upper_body_motion(self):
        plan=validate_plan(forward_trial_preview_plan());self.assertEqual(len(plan['steps']),1)
        step=plan['steps'][0]
        self.assertEqual((step['dx_m'],step['dy_m'],step['yaw_deg']),(.2,0.,0.))
        self.assertEqual((step['arm_cue'],step['hand_cue']),('none','none'))
        self.assertEqual((step['elbow_delta_deg'],step['finger_raw_delta']),(0.,0.))
        self.assertNotIn('hardware_execution_eligible',plan)

    def test_trial_result_summarizes_completion_without_dumping_raw_logs(self):
        result={'completed':True,'stop_confirmed':True,'log':[{'motor':123}]*1000}
        self.assertEqual(trial_result_summary(result),'已完成，四轮停车已确认')
        self.assertNotIn('已完成',trial_result_summary({'completed':False,'error':'stale feedback'}))

    def test_read_failure_never_restamps_or_mutates_source(self):
        snapshot={'captured_monotonic_ns':123,'modalities':{'zed':{'valid':True,'fresh':True,'source_stamp_ns':100}},
                  'joint_positions_rad_m':{'a':.2},'base_pose':{'valid':True,'xyz':[1,2,0]}}
        before=copy.deepcopy(snapshot)
        invalid=invalid_display_snapshot(snapshot,'read_failed')
        self.assertEqual(snapshot,before)
        self.assertEqual(invalid['captured_monotonic_ns'],123)
        self.assertEqual(invalid['modalities']['zed']['source_stamp_ns'],100)
        self.assertFalse(invalid['modalities']['zed']['valid'])
        self.assertFalse(invalid['base_pose']['valid'])
        self.assertEqual(invalid['joint_positions_rad_m'],{})

    def test_partial_distance_is_two_of_four_and_direction_unconfirmed(self):
        source={'valid':True,'channels':{name:{'valid':i%2==0,'distance_m':.5,'address':81+i}
                    for i,name in enumerate(('front','right','rear','left'))}}
        summary=range_summary(source)
        self.assertEqual(summary['count'],2)
        self.assertIn('未确认',summary['direction_label'])
        source['valid']=False
        self.assertEqual(range_summary(source)['count'],0)

    def test_raw_lift_does_not_imply_calibrated_height(self):
        summary=lift_summary({'valid':True,'raw_motor_turns':53.25})
        self.assertEqual(summary['value'],'53.25 圈')
        self.assertIn('高度未标定',summary['note'])

    def test_fresh_disabled_arm_is_not_fault_or_enabled(self):
        source={'valid':True,'data':{'arms':{'left':{'1':{'valid':True,'status_nibble':0,'mos_temperature_C':29}}}}}
        state=arm_feedback_summary(source)
        self.assertEqual((state['fresh'],state['disabled'],state['enabled'],state['other_status']),(1,1,0,0))
        source['valid']=False
        self.assertEqual(arm_feedback_summary(source)['fresh'],0)

    def test_metric_projection_roundtrip_and_equal_axes(self):
        transform=plot_transform([(-2.,3.),(3.,6.)],850,250)
        px=world_to_pixel(2.,5.,transform,850,250)
        back=pixel_to_world(*px,transform,850,250)
        self.assertAlmostEqual(back[0],2.)
        self.assertAlmostEqual(back[1],5.)
        x1=world_to_pixel(1,0,transform,850,250);y1=world_to_pixel(0,1,transform,850,250);origin=world_to_pixel(0,0,transform,850,250)
        self.assertAlmostEqual(math.dist(x1,origin),math.dist(y1,origin))

    def test_grid_bounded_after_large_odometry_offset(self):
        for extent in (2.,100.,1e9):
            transform=plot_transform([(0,0),(extent,extent)],850,250)
            step=grid_step(transform,850,250)
            self.assertLess((850+250)/transform[2]/step+4,100)
        self.assertEqual(tuple(grid_indices(-1e300,1e300,.5)),())
        self.assertEqual(tuple(grid_indices(-math.inf,math.inf,.5)),())


if __name__=='__main__':unittest.main()
