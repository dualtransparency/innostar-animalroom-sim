"""Display orientation for decoded sensor images, never sensor calibration.

Apply once after JPEG decoding and before caching. All thumbnail, observation
and fullscreen consumers share the resulting QImage. Source JPEG bytes, hashes,
timestamps, temperature matrices and camera extrinsics remain unchanged.
"""
from PySide6.QtCore import Qt
from PySide6.QtGui import QImage, QTransform


ROTATION_METADATA_KEY = 'dengo.display_rotation_clockwise_deg'
SCOPE_METADATA_KEY = 'dengo.display_transform_scope'
SENSOR_SIZE_METADATA_KEY = 'dengo.original_sensor_image_size'


def rotate_image(key: str, image: QImage) -> QImage:
    """Return thermal imagery turned 90 degrees clockwise for its mounting.

    Other streams and null images retain object identity. The returned thermal
    copy is explicitly marked as a presentation transform; a cached copy passed
    here again is returned unchanged. Do not use this display image as a sensor
    coordinate system for per-pixel temperatures or geometric calibration.
    """
    if key != 'thermal' or image.isNull():
        return image
    if (image.text(ROTATION_METADATA_KEY) == '90'
            and image.text(SCOPE_METADATA_KEY) == 'presentation_only'):
        return image
    displayed = image.transformed(QTransform().rotate(90), Qt.TransformationMode.FastTransformation)
    displayed.setText(ROTATION_METADATA_KEY, '90')
    displayed.setText(SCOPE_METADATA_KEY, 'presentation_only')
    displayed.setText(SENSOR_SIZE_METADATA_KEY, f'{image.width()}x{image.height()}')
    return displayed
