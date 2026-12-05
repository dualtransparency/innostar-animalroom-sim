"""Derive the elevator envelope from semantic compartment observation centres."""
import math

def calculate(scene):
    heights=sorted({round(t['position'][2],6) for t in scene['inspection_targets']})
    lower,upper=min(heights),max(heights)
    optical_min=.5
    optical_max=math.ceil((upper+.05)*100-1e-9)/100
    return dict(source='assets/scene.json inspection_targets[].position[2]',
        observation_heights_m=heights,optical_range_zero_tilt_m=[optical_min,optical_max],
        lift_range_m=[0.,optical_max-optical_min],neutral_lift_m=lower-optical_min,
        vertical_margin_m=.05,nominal_view_pitch_deg=0.,
        rationale='Optical centre at each compartment centre avoids up-looking. '
                  'Upper centre + 50 mm reserve defines max travel; 500 mm lower service position retained.',
        field_of_view_check={'vertical_fov_deg':70.,'compartment_clear_height_m':.85,
           'minimum_horizontal_distance_for_full_height_m':.425/math.tan(math.radians(35))})
