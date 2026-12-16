# object_detector setup

ROS 2 Humble (Ubuntu 22.04, Python 3.10). Works on CPU out of the box and uses a Coral USB Accelerator automatically when one is plugged in.

## 1. Models

The Edge TPU model and `coco_labels.txt` are tracked in `models/`. The CPU model is fetched at Docker image build time from the URL pinned in `models/models.lock` and verified by SHA-256 (into `/opt/droneos/models` in the dev image and `/workspace/models` in the prod image). To fetch a host copy into `models/` with the same SHA-256 check:

```bash
cd ~/drone-os && scripts/fetch_models.sh
```

## 2. Image

```bash
cd ~/drone-os
docker build -t dev-object_detector:humble-coral -f docker/dev/object_detector.dev.Dockerfile .
```

What it installs (`ros:humble` base):

- **libedgetpu** (Coral runtime): uses feranick's maintained Ubuntu 22.04 builds of `google-coral/libedgetpu` (`libedgetpu1-std_16.0tf2.17.1-1.ubuntu22.04_amd64.deb` from https://github.com/feranick/libedgetpu/releases, tag `16.0TF2.17.1-1`). `std` = standard clock; `max` is faster but runs the Coral hot.
- **tflite_runtime 2.17.1** for `cp310` from https://github.com/feranick/TFlite-builds/releases (`v2.17.1`). `libedgetpu` is built against a matching TensorFlow version, so keep `TF_VER`, `EDGETPU_TAG`, and `EDGETPU_DEB` aligned.
- `numpy<2` (ROS 2 Humble's `rclpy` is built against NumPy 1.x).

For `arm64` (Raspberry Pi 64-bit), override the deb/wheel build args to the matching `arm64` / `linux_aarch64` artifacts (see `docker/prod/`).

## 3. Run

```bash
cd ~/drone-os
docker compose -f docker/dev/docker-compose.object_detector.yml up -d
docker logs -f object_detector_node
```

`docker/dev/docker-compose.object_detector.yml` mounts `src/object_detector/`, `models/`, and the built ROS 2 workspace `install/` (read-only, for `drone_interfaces` messages) and starts all 6 services for the 3-drone sim:
- `object_detector`, `object_detector2`, `object_detector3` (`drone1` tries Edge TPU first with 22 passes; `drone2` and `drone3` run CPU-only with 8 passes)
- `lz_assessor`, `lz_assessor2`, `lz_assessor3` (per-drone landing-pad occupancy assessment on `/<drone>/lz_assessment`)

To run only `drone1`'s detector and landing-zone assessor in a single-drone setup:

```bash
docker compose -f docker/dev/docker-compose.object_detector.yml up -d object_detector lz_assessor
```

Expected log on `object_detector_node`: `drone1: /drone1/camera -> /drone1/detections, model ... (edgetpu)` (or `(cpu)`), followed every 10 s by frame timing stats. Without a Coral plugged in, `object_detector_node` logs `Edge TPU not available (Failed to load delegate from libedgetpu.so.1); using CPU` (along with a harmless `Delegate ... has no attribute '_library'` note from `tflite_runtime`) and continues on CPU.

Check detections on ROS 2 or via `rosbridge`: subscribe to `/drone1/detections` (`std_msgs/msg/String`).

## 4. Coral USB Accelerator (sim host or companion computer)

1. Plug the Coral into a **USB 3** port (blue) with its USB-C cable.
2. Install the udev rule (covers both USB IDs used by the Coral before and after firmware load):
   ```bash
   sudo cp ~/drone-os/config/udev/99-coral-edgetpu.rules /etc/udev/rules.d/
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ```
3. Unplug and re-plug the Coral.
4. Check `lsusb | grep -iE '1a6e|18d1'`: shows `1a6e:089a Global Unichip Corp.` before first use, then re-enumerates as `18d1:9302 Google Inc.` once firmware loads. Because the USB ID changes at runtime, `object_detector` mounts `/dev/bus/usb` with cgroup rule `c 189:* rmw` rather than a static device node.
5. `docker restart object_detector_node` — logs should show `(edgetpu)`. If initialization fails, the node falls back to CPU automatically.

## 5. Camera mount

Ground projection in both the Command Center and `lz_assessor` relies on accurate `camera_pitch_deg` and `camera_hfov_deg` parameters (`camera` block in `/<drone>/detections`):

- **Simulation**: `x500_mono_cam_hd` (`config/sim/models/x500_mono_cam_hd/`), camera pitched **45 deg down**, HFOV **1.74 rad = 99.7 deg**, **`1280x960`**, 15 Hz (VFOV ~83.9 deg, spanning ~3 to ~87 deg below the horizon at level hover). See [config/sim/px4_models/README.md](../../config/sim/px4_models/README.md) for model details and the optional `640x480` override.
- **Real drone**: Raspberry Pi camera via `camera_ros` (`docker/prod/docker-compose.yml`). Mount 45 deg nose-down to match and set `camera_hfov_deg` to the lens's actual horizontal field of view.

## Troubleshooting

- `no pose` warning: `install/` is not built or mounted (`colcon build --packages-select drone_interfaces`).
- No messages on `/<drone>/detections`: verify `/<drone>/camera` is publishing `rgb8` or `bgr8` (`FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/config/dds/fastdds_localhost.xml ros2 topic hz /drone1/camera`).
- False positives on distant foliage: raise `threshold`, or keep CPU-only flights at <= 20 m where targets span enough pixels for SSD MobileNet v2.
