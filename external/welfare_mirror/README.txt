Welfare mirror detector — isolated CPU worker

Setup on the Linux robot board:
  bash scripts/setup_welfare_mirror.sh
If an unavailable local proxy blocks downloads, opt into a direct connection:
  MIRROR_SETUP_DIRECT=1 bash scripts/setup_welfare_mirror.sh

Interpreter: ~/.local/share/dengo/mirror-tools/bin/python
Worker: scripts/welfare_mirror_detector.py
Tests: scripts/test_welfare_mirror_detector.py
No colcon build, root privileges, service changes, GPU, Torch or ROS changes.
Setup uses precompiled wheels only and an explicit isolated installation target.
Runtime is offline, does not download models and never opens devices.

Protocol: one JSON object per line, stdin requests / stdout responses.
Request:
  {"frame_id":1,"width":192,"height":256,"gray_b64":"...","mode":"human_face"}
- gray_b64: strict base64 of exactly width*height raw uint8 grayscale pixels.
- width/height: positive integers, at most 640 each, product at most 640*480.
- frame_id: signed 64-bit integer or string of at most 128 characters.
- mode: human_face or warm_region.
- A caller should allow only one outstanding request and drop obsolete frames.
- All coordinates refer to the supplied image as-is; caller performs rotation
  and mirror before sending, not again on detected boxes.

Response:
  {"frame_id":1,"detections":[],"detector":"warm_region_fallback",
   "inference_ms":4.2,"message":"..."}
Each detection: {"bbox":[x,y,w,h],"label":"face_candidate","score":0.9}.
Normalized coordinates are clamped to 0..1; at most 3 boxes per frame.
Malformed input yields error=invalid_request and no detections; the stream
continues. Missing dependencies yield error=dependencies_missing.
Lines are capped near 414 KB with bounded-memory discard of oversized lines.
Stdout contains only JSON. Diagnostics are capped to 10 short stderr messages.

human_face uses YuNet on CPU at maximum 320-pixel long edge, with stride 32
padding, confidence >= 0.7 and NMS 0.3. A missing, incompatible or checksum-invalid
model causes a bright-region fallback, also used when no face is detected.
warm_region uses contrast and connected components on a max 160-pixel image;
rejects low contrast and near-whole-frame blobs. Its score is visual salience,
not a class probability. Neither mode recognizes identity or animal species.

The bundled model and license are pinned by commit, official URLs, and SHA256
in model_metadata.json. Upstream explicitly supports the 2023mar model on
OpenCV 4.x. Its standard face benchmarks do not validate thermal detection.
The fallback is called a warm/bright region solely to support mirror feedback;
gray brightness is not a calibrated temperature or proof of living subjects.
No monkey classifier or validated animal recognition is included.
