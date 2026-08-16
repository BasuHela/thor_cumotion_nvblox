# RealSense D435 notes

Distilled bring-up facts for the RealSense path in
`fr3_nvblox_config/launch/fr3_nvblox.launch.py` (`camera:=realsense`). These are
the load-bearing details; the rest of the launch file's docstring has more.

## 1. Serial pinning is mandatory

If more than one D435 is attached, an unpinned driver opens whichever it
enumerates first — a coin flip. Always pass the serial:

```bash
rs-enumerate-devices -s                       # find your serial
bash scripts/bringup_nvblox.sh ground_serial:=<YOUR_SERIAL>
```

The committed default `ground_serial` is for one specific rig; change it.
(`realsense_rig:=wrist` and `:=dual` refuse to start unless
`wrist_tf_calibrated:=true`, because the second camera on the reference rig has
no hand-eye calibration and therefore no honest transform.)

## 2. The camera extrinsic must be YOURS

nvblox maps in the `base` frame; the depth camera is placed by a static
`base -> <name>_depth_optical_frame` transform published by the launch file. The
committed `ground_cam_xyz` / `ground_cam_quat` were calibrated for one physical
rig and are meaningless for yours. Override per-run (no code edit):

```bash
bash scripts/bringup_nvblox.sh \
  ground_serial:=<SERIAL> \
  ground_cam_xyz:="[x, y, z]" \
  ground_cam_quat:="[qx, qy, qz, qw]"     # ROS optical convention: +z out of lens
```

nvblox does **not** degrade gracefully on a wrong extrinsic — it fuses real
depth at the wrong pose with full confidence, producing a confidently wrong
map. Calibrate before trusting anything downstream. A quick hand-measured pose
is fine for a first smoke test; use a ChArUco / hand-eye solve for real use.

## 3. Fast DDS large-image profile (already wired)

An 848×480 16UC1 depth frame is ~814 KB and does **not** fit the stock 512 KiB
Fast DDS shared-memory segment — without a fix you silently lose a large
fraction of frames before nvblox ever sees them. `config/fastdds_large_image.xml`
enlarges the segment, and the launch file applies it **writer-side**, on the
camera-driver process, via `additional_env` (measured: profile on the publisher
= 10/10 streams flat 30 Hz; profile on the subscriber only = 0/6). You don't
have to do anything — just don't export `FASTRTPS_DEFAULT_PROFILES_FILE`
globally, which would leak the profile onto every process.

## 4. RMW

Use `rmw_cyclonedds_cpp` for stable dual-camera 30 Hz streaming on Thor
(`thor_env.sh` sets it). The depth stream is Z16 → reaches ROS as 16UC1 (mm),
which nvblox handles natively; there is no encoding to choose on this path.

## 5. Depth-only by default

The launch runs `rs_enable_color:=false` — nvblox integrates depth only for
collision mapping, and a second ~921 KB/frame colour stream costs USB bandwidth
and DDS segment for nothing. Turn it on (`rs_enable_color:=true`) only to eyeball
the scene.

## 6. No camera? Emulate one

`camera:=synthetic` swaps the D435 for a depth-camera emulator that publishes
onto the exact same topics nvblox subscribes to, so you can bring up and test
the whole nvblox→cuMotion pipeline with no hardware attached.
