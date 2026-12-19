# Vision calibration artifacts

This is the repository location for reviewed, shared camera and hand-eye
calibration results. It is deliberately separate from both the calibration
programs in `src/eai_robot/calibration/` and the SCS215 joint
calibration files directly under `calibration/`.

Reserve these artifact families:

- `cameras/<camera_id>/intrinsics.json` — camera model, image dimensions,
  intrinsic matrix, distortion model and coefficients.
- `rigs/<rig_id>/hand_eye.json` — calibrated transform, explicit source and
  destination frames, units, and the camera/robot mounting identity it applies
  to.
- `rigs/<rig_id>/extrinsics.json` — fixed camera-to-workstation transform
  (`destination_T_source`, metres) with explicit frames and validity scope.

Only the approved `intrinsics.json`, `hand_eye.json` and `extrinsics.json`
result files are allowlisted for Git. Keep raw images, pose samples, solver
intermediates, and unapproved candidates in ignored
`local_artifacts/experiments/<timestamp>_vision-calibration/` directories.
Each promoted result needs enough provenance and residual/error information to
judge whether it is valid for the current physical setup. Do not put host camera
indices, usernames, or absolute machine paths in shared files.

## Currently tracked

Reviewed top-camera files promoted on 2026-12-19:

- `cameras/top_icspring_b/intrinsics.json` — 640x480 pinhole from the
  2026-12-18 40-view ChArUco fit, RMS 0.54 px, max per-view 0.84 px; status
  `candidate`, physical asset label pending confirmation.
- `rigs/b_top_v1/extrinsics.json` — `mat_T_cam_top` from 8 hand-read mat grid
  anchors with 11 holdout points, RMS 0.98 mm, max 1.73 mm; status `candidate`,
  valid for the cutting-mat top frame until camera or mat moves. Translation was
  rebased on 2026-12-19 from the old provisional mat origin (width 22 cm, length
  21 cm) to the confirmed origin (width 20 cm, length 15 cm), shifting camera XY
  by +60/-20 mm.

The collaborator-supplied results remain tracked under the flat names that the
servo code and the offline tests load, because a clean checkout otherwise cannot
run either:

- `camera_intrinsics.json` — 640x480 pinhole, 8x6 chessboard with 19.6 mm
  squares, 19 accepted views, RMS 0.41 px, mean reprojection error 0.35 px.
- `hand_eye_result.json` — Park's method, 15 pose pairs, with the board-origin
  residual and consistency figures kept for judging validity.

These two predate the asset-id scheme above, so they are the one exception to
the `cameras/<id>/` and `rigs/<id>/` layout. Promoting them into it is a rename
plus an agreed id, not a recalibration; new results should go straight to the
structured paths.

The hand-eye file arrived with an absolute Windows path in
`preprocessing.source_dataset`. It now reads as a description of the sample set,
and neither file contains a machine path.

The exact schema and asset IDs should be agreed with the calibration
collaborator before the first result is promoted. A resolution, lens, camera,
or mounting change may invalidate the corresponding result.
