# object_detector

Camera object detection and landing-pad occupancy assessment for DroneOS drones. One ROS 2 Humble detector node per drone (`camera_object_detector.py`) reads the drone camera, runs SSD MobileNet v2 (COCO) with `tflite_runtime`, and publishes compact JSON detections that the Fleet API relays to the Command Center (boxes drawn on the camera view, people and vehicles projected onto the map) and `lz_assessor.py` projects onto landing pads for the onboard landing-zone check.

- **Edge TPU (Coral USB)** when the device and `libedgetpu.so.1` are present, **CPU fallback** otherwise (same image, chosen at startup and logged as `(edgetpu)` / `(cpu)`).
- PyCoral is **not** used: its last release (2.0.0, 2021-07-26) ships Linux wheels for Python <= 3.9 only, and ROS 2 Humble uses Python 3.10 (https://github.com/google-coral/pycoral/releases).
- Setup, Coral plug-in steps and troubleshooting: [SETUP_GUIDE.md](SETUP_GUIDE.md).

## Topics

| Topic | Type | Notes |
|---|---|---|
| `/<drone>/camera` (in) | `sensor_msgs/Image` | `rgb8` (`bgr8` also accepted); sim default: `1280x960` (`x500_mono_cam_hd`) ~11–15 Hz; best effort, depth 1 |
| `/<drone>/drone_state` (in) | `drone_interfaces/DroneState` | `drone_core` 10 Hz state, used for `pose` |
| `/<drone>/detections` (out) | `std_msgs/String` (JSON) | <= 5 Hz, ~0.2–1 KB, never `NaN` |
| `/<drone>/detected_objects` (out) | `visualization_msgs/MarkerArray` | one `TEXT` marker per object, normalized image coords |

No annotated image is published (saves link bandwidth).

### `/<drone>/detections` JSON

```json
{"stamp": 264.4,
 "model": "ssd_mobilenet_v2_coco_quant_postprocess.tflite (cpu)",
 "fps": 5.0, "infer_ms": 165.2,
 "camera": {"pitch_deg": 45.0, "hfov_deg": 99.7, "width": 1280, "height": 960},
 "objects": [{"label": "person", "score": 0.84, "box": [0.4371, 0.5416, 0.4486, 0.5649]}],
 "pose": {"north": -0.05, "east": 0.12, "alt": 21.15, "heading_deg": 210.0, "roll_deg": -0.5, "pitch_deg": 0.2,
          "age_ms": 35}}
```

- `stamp`: camera header stamp (sim time in SITL), seconds.
- `fps`: frames actually processed per second (last 2 s); `infer_ms`: mean time per frame across all passes.
- `camera.pitch_deg`: mount pitch, **positive = down**. `hfov_deg`, `width`, `height`: of the full frame.
- `objects`: at most `max_objects` (10), highest score first. `box` = `[x1, y1, x2, y2]` **normalized to the full frame** (`0..1`, `x` right, `y` down), whichever tile it was found in.
- `pose` (optional): `drone_core` state received closest to the frame: `north` = `local_x`, `east` = `local_y` (PX4 local NED metres from the EKF origin), `alt` = `drone_core`'s `height_above_home` (m above PX4 Home; `null` while Home or local position is unknown, in which case no ground spot is projected), `heading_deg` `0` = north, clockwise. Omitted when no state was received within `pose_max_age` (150 ms) of the frame; `age_ms` is that gap. `roll_deg` / `pitch_deg`: body attitude from the same `DroneState` sample (`vehicle_attitude`, ZYX Euler of FRD -> NED: **roll + = right side down, pitch + = nose up**), omitted until `drone_core` has an attitude sample (never `NaN`). Camera pitch relative to the ground is `camera.pitch_deg - pose.pitch_deg` (down positive).

## How detection works

The SSD MobileNet v2 input is `300x300`. Shrinking a `1280x960` (or `640x480`) frame directly to `300x300` makes a person at 20–30 m only a few pixels tall, so each frame is processed as:

1. a grid of `tile_size` squares (default `150` px; `200` px in the `1280x960` sim compose), evenly spread with slight overlap across the vertical band `[tile_top, tile_bottom]` of the frame height — e.g. `7x3 = 21` tiles at `25–80 %` on `1280x960` (`drone1`), or `5x3 = 15` tiles at `20–100 %` with the bare defaults on `640x480` — each scaled to `300x300`;
2. plus one pass on the whole frame (`whole_frame`), for large / near objects.

Results from all passes are mapped back to full-frame coordinates and merged per label (overlap >= 0.4 by IoU or intersection over the smaller box), then filtered by `labels_allowed` (`person`, `car`, `truck`, `bus`, `bicycle`, `motorcycle`), `threshold` (`0.6`), and `max_box_area` (`0.10` of the frame).

## Parameters

| Name | Default | Notes |
|---|---|---|
| `drone_name` | `drone1` | topic prefix |
| `camera_topic` | `/<drone>/camera` | input `sensor_msgs/Image` |
| `model_cpu` / `model_edgetpu` | `/workspace/models/ssd_mobilenet_v2_coco_quant_postprocess[_edgetpu].tflite` | compose overrides `model_cpu` to `/opt/droneos/models/...` |
| `labels_path` | `/workspace/models/coco_labels.txt` | COCO label map |
| `use_edgetpu` | `true` | try the Edge TPU delegate first |
| `threads` | `2` (`drone1` compose: `4`, `drone2/3`: `1`) | CPU interpreter threads |
| `threshold` | `0.6` | minimum detection score |
| `labels_allowed` | `person, car, truck, bus, bicycle, motorcycle` | `[]` = all COCO labels |
| `max_box_area` | `0.10` | drop boxes larger than this fraction of the frame |
| `tiles` / `tile_size` / `tile_top` / `tile_bottom` / `whole_frame` | `true` / `150` / `0.2` / `1.0` / `true` | compose overrides per drone for `1280x960` (see below) |
| `max_infer_hz` / `publish_hz` | `5` / `5` | publish is hard-capped at 5 Hz |
| `max_objects` | `10` | max objects per frame |
| `camera_pitch_deg` / `camera_hfov_deg` | `45` / `99.7` | reported in JSON; set to match the real mount |
| `pose_max_age` | `0.15` s | max `DroneState` age for ground projection |

## Fleet setup in the sim (all three drones, `1280x960` camera)

All three simulated drones use `x500_mono_cam_hd` (`1280x960`, HFOV `99.7` deg, `45` deg down; see [config/sim/px4_models/README.md](../../config/sim/px4_models/README.md)). [docker/dev/docker-compose.object_detector.yml](../../docker/dev/docker-compose.object_detector.yml) runs all three detector nodes plus three `lz_assessor` nodes (`lz_assessor`, `lz_assessor2`, `lz_assessor3`). With a single Coral USB Accelerator on the sim host:

| Service / container | Drone | Backend | Passes | ms per frame | fps | CPU |
|---|---|---|---|---|---|---|
| `object_detector` / `object_detector_node` | `drone1` | Edge TPU | 22: 7x3 tiles of 200 px at 25–80 % + whole | ~300 | 3.2 | ~60 % |
| `object_detector2` / `object_detector_node2` | `drone2` | CPU, 1 thread | 8: 7 tiles of 200 px at y 400–600 + whole | ~262 | 2.5 (cap) | ~80 % |
| `object_detector3` / `object_detector_node3` | `drone3` | CPU, 1 thread | same as `drone2` | ~260 | 2.5 (cap) | ~84 % |

Gazebo RTF over 120 s on a Ryzen 9 3900X with 3x PX4 SITL + Gazebo running:

| Setup | RTF |
|---|---|
| `drone1` HD + detector, `drone2/3` `640x480` | 0.953 |
| all HD, `drone2/3` detectors 2 threads x 22 passes | 0.750 (30 s) |
| all HD, `drone2/3` detectors off | 0.899 (30 s) |
| **all HD, `drone2/3` detectors 1 thread x 8 passes (default compose)** | **0.837** (0.809 on second run) |
| `drone1+drone2` HD + detectors, `drone3` `640x480` without detector | 0.912 |

PX4 SITL runs lockstep with Gazebo, so RTF < 1 only slows wall-clock time without changing flight dynamics. `drone2` and `drone3` run the lighter 8-pass CPU configuration so a single sim host keeps high RTF; real drones each carry their own Coral and use `drone1`'s settings.

30 m results with `drone1`'s `1280x960` Edge TPU settings (heading 210, 60 s / 200 messages): person by hatchback `66/200`, SUV `17/200`, far people `150/200`, hatchback `0`; flickering false positives `12/200` (longest run 2 consecutive messages, filtered out by the 3-hit confirmation rule). On `640x480` CPU (`tflite_runtime` 2.17.1, 4 threads, 16 passes ~165 ms/frame), keep altitude <= 20 m (`45/56` person hits at 20 m vs `3/60` at 30 m).

## Landing-pad occupancy (`lz_assessor.py`)

`lz_assessor.py` is the perception half of the onboard landing-spot check. It subscribes to `/<drone>/detections`, PX4 Home from `/<drone>/drone_state`, and verified pads from `/<drone>/landing_pads` (`geofence_loader`), projects each detection onto **each pad's own ground height** (`alt_m` relative to Home), confirms tracks with 3 hits within 4 s, and publishes `drone_interfaces/LzAssessment` per pad on `/<drone>/lz_assessment`:
- `OCCUPIED_YES` when a confirmed person or vehicle is within `8 m` of the pad now or within the last `10 s`
- `OCCUPIED_UNKNOWN` when no detector frame with a valid pose arrived within `3 s` (never treated as clear)
- `frame_saw_spot` when the pad centre was inside the camera footprint

Pure geometry and tracking rules live in `lz_rules.py` (tested without ROS via `pytest src/object_detector/test_lz_rules.py`).

## Files

| File | Description |
|---|---|
| `camera_object_detector.py` | Per-drone TFLite / Edge TPU ROS 2 object detector node |
| `lz_assessor.py` | Per-drone ROS 2 landing-pad occupancy node (`/<drone>/lz_assessment`) |
| `lz_rules.py` | Pure-Python projection, multi-frame confirmation, and pad occupancy logic |
| `test_lz_rules.py`, `test_state_pose.py`, `test_clean_stop.py` | Unit and clean-stop tests |
| [docker/dev/object_detector.dev.Dockerfile](../../docker/dev/object_detector.dev.Dockerfile) | Dev image `dev-object_detector:humble-coral` (`libedgetpu` + `tflite_runtime` 2.17.1) |
| [docker/dev/docker-compose.object_detector.yml](../../docker/dev/docker-compose.object_detector.yml) | Compose stack running `object_detector` + `object_detector2` + `object_detector3` and `lz_assessor` + `lz_assessor2` + `lz_assessor3` |
| [models/](../../models/) | `coco_labels.txt`, Edge TPU `.tflite`, and `models.lock` (fetched by [scripts/fetch_models.sh](../../scripts/fetch_models.sh)) |
| [config/udev/99-coral-edgetpu.rules](../../config/udev/99-coral-edgetpu.rules) | Host udev rule for the Coral USB Accelerator |
| [config/sim/models/x500_mono_cam_hd/](../../config/sim/models/x500_mono_cam_hd/) | Default `1280x960` 45-deg-down simulation camera model (see [config/sim/px4_models/README.md](../../config/sim/px4_models/README.md)) |
