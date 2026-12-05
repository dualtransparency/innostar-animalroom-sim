# ZED 2i CPU stereo depth reference material

Retrieved 2026-11-29 for the robot's paired ZED 2i serial **37220230**.
These are research references and the camera's factory calibration. No camera
firmware, EEPROM, exposure settings, robot interfaces or services were changed
while retrieving them.

## Factory calibration

`SN37220230.conf` was downloaded over HTTPS from
<https://calib.stereolabs.com/?SN=37220230>.
SHA-256: `73a5e307bccfe42aed2870bd922ee070943416b96bb44fb50ecf313ec2117c42`.
The device serial must match before using this calibration. It is not a generic
calibration for all ZED 2i cameras.

The vendor documents this retrieval method and the units in
[Camera Calibration](https://docs.stereolabs.com/docs/development/zed-sdk/modules/camera/camera-calibration)
and [What is the calibration file?](https://support.stereolabs.com/articles/3095519603-what-is-the-calibration-file).
The camera currently publishes each raw eye at 672 x 376; use the `*_CAM_VGA`
sections, not HD intrinsics without a precise crop/scale transform.

- `K` uses `fx`, `fy`, `cx`, `cy` in pixels.
- The five-coefficient distortion vector is `[k1, k2, p1, p2, k3]` from that
  same VGA section. Do not mix it with the separately fitted `*_DISTO` model.
- Rotation is `cv2.Rodrigues([RX_VGA, CV_VGA, RZ_VGA])`, a rotation vector,
  not sequential Euler rotations.
- OpenCV left-to-right translation is `[-abs(Baseline), TY, TZ]` in mm.
  This file has unsuffixed `TY`/`TZ`, not `TY_VGA`/`TZ_VGA`.
  Divide the complete translation by 1000 for metre-valued reprojection.
- Actual translation here: `[-0.11992, -0.000103002, 0.000331802]` metres.

The negative baseline convention is confirmed by the vendor's
[OpenCV Python sample](https://github.com/stereolabs/zed-opencv-native/blob/master/python/zed_opencv_native.py)
and [vendor staff explanation](https://community.stereolabs.com/t/baseline-value-in-conf-calibration-file/283).
The calibration file stores the baseline magnitude, whereas OpenCV's transform
requires a negative X translation.

## CPU algorithm references and implementation cautions

The official [zed-open-capture depth example](https://github.com/stereolabs/zed-open-capture/blob/dde69eecbebf6ef49ff39e39a5770e37cd9964d0/examples/zed_oc_depth_example.cpp)
demonstrates rectification and OpenCV StereoSGBM without ZED SDK CUDA depth.
`calibration.hpp` and `zed_oc_depth_example.cpp` are downloaded from that pinned
commit; original copyright/license headers remain in the files. The separate
`zed_opencv_native.py` snapshot is reference-only. Digests and numerical
rectification reference values are recorded in `provenance.json`.

Do not copy the old example indiscriminately: its calibration helper reads
resolution-suffixed TY/TZ fields and uses a positive baseline. Its visualization
also changes a disparity buffer before later computing depth. Our implementation
must use the negative OpenCV baseline, preserve this camera's unsuffixed TY/TZ,
and calculate depth from the original disparity (`StereoSGBM` int16 / 16), never
from color-normalized or offset display values.

Stereo depth is a geometric estimate from both real images and the factory
baseline. Showing one RGB eye does not remove the second image needed for depth.
It is not monocular AI depth or a direct sensor depth channel. CPU SGBM does not
claim parity with the official CUDA/AI SDK, runtime self-calibration, or validated
obstacle avoidance. Invalid disparities, occlusions, low texture, reflections,
unrectified borders and failed left/right consistency should remain invalid,
not become zero range or invented fill. A fresh depth result retains its input
frame timestamp; processing must not make old source data appear new.
