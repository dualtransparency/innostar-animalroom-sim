#!/usr/bin/env python3
"""Pure optional-expression policy; never weakens base or device health checks."""
import copy

UPPER_BODY_FAILURE_POLICY = 'pause_confirm_then_base_only'
POSTURE_BLOCKER_CODES = frozenset(('compiled_arm_reference', 'arm_pose', 'native_elbow_limit'))


def base_only_route_proposal(proposal):
    """Create an explicit candidate for preview; never mutate an executing plan."""
    if not isinstance(proposal, dict) or proposal.get('source', {}).get('type') not in ('route', 'waypoints'):
        raise ValueError('Optional upper-body fallback is only available for navigation routes')
    candidate = copy.deepcopy(proposal)
    motion = candidate.get('motion', {})
    if motion.get('type') == 'waypoints':
        motion['upper_body_cue'] = 'none'
    elif motion.get('type') == 'semantic_steps':
        for step in motion['steps']:
            step.update(arm_cue='none', elbow_delta_deg=0., hand_cue='none', finger_raw_delta=0.)
    else:
        raise ValueError('Unknown route motion type for optional upper-body fallback')
    title = str(candidate['source']['title'])
    candidate['source']['title'] = title[:240] + ' · 仅底盘'
    return candidate


def warning_summary(warnings):
    """Bound IPC and keep diagnostic warnings separate from blocking faults."""
    if not isinstance(warnings, list):
        return []
    return [{'code': str(item.get('code', 'warning'))[:80],
             'message': str(item.get('message', ''))[:600]}
            for item in warnings[:20] if isinstance(item, dict)]
