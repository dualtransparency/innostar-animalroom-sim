#!/usr/bin/env python3
"""Pure conservative speed envelope from fresh directional range observations.

This is not collision-free-space certification or a measured braking model.
Unknown travel directions retain the user-selected skip-invalid behavior at a
reduced speed. New valid close observations request a task-preserving pause.
"""
import math


UNKNOWN_CAP_M_S = .10
REACTION_S = .40
BRAKING_M_S2 = .125
RESERVE_M = .30


def finite(value):
    try:return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:return False


def fresh_ranges(record, boot_id, now):
    if not isinstance(record, dict):return {}
    stamp=record.get('monotonic_ns')
    if (record.get('schema_version') != 1 or record.get('kind') != 'distance'
            or record.get('online') is not True or record.get('boot_id') != boot_id
            or record.get('direction_mapping_verified') is not True
            or not finite(stamp) or not 0 <= now-stamp/1e9 <= .5):return {}
    result={};sensors=record.get('sensors')
    if not isinstance(sensors,dict):return result
    for name,item in sensors.items():
        if name not in ('front','right','rear','left') or not isinstance(item,dict):continue
        value,source=item.get('distance_m'),item.get('monotonic_ns')
        if (item.get('valid') is True and item.get('status_code') == 0
                and finite(value) and .04 <= value <= 4. and finite(source)
                and source <= stamp and 0 <= now-source/1e9 <= .5):result[name]=value
    return result


def route_speed_limit(segment, odometry, distance, boot_id, now):
    requested=segment.get('speed_limit_m_s',.05 if segment['base_type']!='hold' else 0.)
    if not finite(requested) or not 0 <= requested <= .5:raise ValueError('Invalid segment speed cap')
    result=dict(requested_speed_limit_m_s=requested,speed_limit_m_s=requested,
        brake_required_directions=[],safe_release_m={},travel_directions=[],
        unknown_travel_directions=[],reason='segment_limit',braking_model_ground_verified=False)
    if segment['base_type']!='translate':return result
    dx,dy=segment['dx_m'],segment['dy_m'];length=math.hypot(dx,dy)
    if length <= 0:raise ValueError('Translation requires a nonzero direction')
    ux,uy=dx/length,dy/length
    directions=[]
    if abs(ux)>.01:directions.append('front' if ux>0 else 'rear')
    if abs(uy)>.01:directions.append('left' if uy>0 else 'right')
    readings=fresh_ranges(distance,boot_id,now)
    measured=math.hypot(odometry.get('vx_m_s',0.),odometry.get('vy_m_s',0.))
    if not finite(measured):raise ValueError('Invalid measured base speed')
    stopping=RESERVE_M+REACTION_S*measured+measured*measured/(2*BRAKING_M_S2)
    cap=requested;missing=[];brake=[];release={}
    for name in directions:
        value=readings.get(name)
        if value is None:
            missing.append(name);cap=min(cap,UNKNOWN_CAP_M_S);continue
        available=max(0.,value-RESERVE_M)
        allowed=BRAKING_M_S2*(math.sqrt(REACTION_S**2+2*available/BRAKING_M_S2)-REACTION_S)
        cap=min(cap,allowed)
        if value <= max(.35,stopping):
            brake.append(name);release[name]=max(.45,stopping+.10)
    result.update(speed_limit_m_s=max(0.,cap),brake_required_directions=brake,
        safe_release_m=release,travel_directions=directions,unknown_travel_directions=missing,
        reason='early_obstacle_brake' if brake else 'range_limited' if cap<requested and not missing
        else 'missing_range_speed_limit' if missing and cap<requested else 'segment_limit')
    return result
