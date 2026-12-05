"""Original procedural monkey placeholders, metres, Z up; no downloaded assets.

These static non-colliding visual primitives depict simulated occupancy only.
They do not implement animal physiology, animation, welfare, or real identities.
"""

COLORS = {
    'animal_fur': [.29, .22, .16, 1],
    'animal_chest': [.53, .43, .31, 1],
    'animal_face': [.72, .51, .40, 1],
    'animal_ear': [.53, .32, .26, 1],
    'animal_eye': [.025, .019, .016, 1],
    'animal_eye_glint': [.91, .89, .81, 1],
}

SKELETON_EDGES=[('pelvis','neck'),('neck','head'),('head','nose')]
for _side in ['left','right']:
    SKELETON_EDGES.extend([('neck',_side+'_shoulder'),(_side+'_shoulder',_side+'_elbow'),
        (_side+'_elbow',_side+'_wrist'),('pelvis',_side+'_hip'),(_side+'_hip',_side+'_knee'),(_side+'_knee',_side+'_ankle')])

def skeleton_points(center,deck_z,front_sign):
    local={'pelvis':[0,-.02,.12],'neck':[0,.01,.35],'head':[0,.01,.45],'nose':[0,.13,.428]}
    for side,sign in [('left',-1),('right',1)]:
        for joint,p in [('shoulder',[.112,.012,.33]),('elbow',[.161,.085,.195]),
                        ('wrist',[.112,.168,.081]),('hip',[.11,-.013,.092]),
                        ('knee',[.137,.039,.083]),('ankle',[.154,.163,.020])]:
            local[side+'_'+joint]=[sign*p[0],p[1],p[2]]
    return {name:[center[0]+p[0],center[1]+front_sign*p[1],deck_z+.008+p[2]] for name,p in local.items()}


def monkey_parts(animal_id, center, deck_z, front_sign):
    """A seated, 0.57 m high monkey within a 0.74 × 0.84 m compartment.

    Local +y is the direction of its face (toward the room aisle). The tail curls
    beside the body; every primitive stays inside the compartment clearance.
    """
    cx, cy = center
    parts = []

    def position(p):
        return [cx + p[0], cy + front_sign*p[1], deck_z + .008 + p[2]]

    def oval(name, p, radii, material='animal_fur'):
        parts.append(dict(id=animal_id+'__'+name, type='ellipsoid', center=position(p),
                          radii=radii, material=material, rgba=COLORS[material],
                          semantic_id=animal_id, collision=False, category='animal'))

    def limb(name, a, b, radius, material='animal_fur'):
        parts.append(dict(id=animal_id+'__'+name, type='capsule', a=position(a),
                          b=position(b), radius=radius, material=material,
                          rgba=COLORS[material], semantic_id=animal_id,
                          collision=False, category='animal'))

    oval('body', [0, -.03, .225], [.13, .105, .19])
    oval('chest', [0, .061, .255], [.09, .025, .12], 'animal_chest')
    oval('head', [0, .009, .442], [.092, .087, .097])
    oval('face', [0, .080, .439], [.071, .030, .065], 'animal_face')
    oval('muzzle', [0, .105, .413], [.045, .024, .027], 'animal_face')
    oval('nose', [0, .125, .428], [.017, .009, .010], 'animal_ear')
    for side in [-1, 1]:
        tag = 'left' if side < 0 else 'right'
        oval(tag+'_ear', [side*.094, .013, .451], [.030, .020, .041])
        oval(tag+'_ear_inner', [side*.100, .031, .451], [.020, .005, .028], 'animal_ear')
        oval(tag+'_eye', [side*.028, .108, .456], [.010, .007, .012], 'animal_eye')
        oval(tag+'_glint', [side*.028-.002, .114, .459], [.003, .002, .003], 'animal_eye_glint')
        limb(tag+'_upper_arm', [side*.112, .012, .330], [side*.161, .085, .195], .033)
        limb(tag+'_forearm', [side*.161, .085, .195], [side*.111, .153, .095], .026)
        oval(tag+'_hand', [side*.112, .168, .081], [.032, .040, .022], 'animal_face')
        oval(tag+'_thigh', [side*.110, -.013, .092], [.067, .087, .088])
        limb(tag+'_shin', [side*.137, .039, .083], [side*.155, .131, .036], .030)
        oval(tag+'_foot', [side*.154, .163, .020], [.039, .070, .019], 'animal_face')
    tail = [[0, -.108, .103], [.10, -.192, .065], [.215, -.173, .042],
            [.268, -.075, .027], [.271, .059, .023], [.236, .149, .025]]
    for i, (a, b) in enumerate(zip(tail, tail[1:])):
        limb('tail_'+str(i), a, b, .018-i*.002)
    return parts
