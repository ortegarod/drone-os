"""Static invariants for Docker Compose files and simulation ROS 2 launchers."""

import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]
UDEV_RULES = REPO / "config" / "udev" / "99-droneos-px4.rules"
RUN_SH = REPO / "config" / "sim" / "scripts" / "run.sh"
DDS_PROFILE = REPO / "config" / "dds" / "fastdds_localhost.xml"
DDS_PROFILE_TARGET = "/etc/droneos/fastdds_localhost.xml"
PROFILES_ENV = "_".join(("FASTRTPS", "DEFAULT", "PROFILES", "FILE"))
LOCALHOST_ONLY_ENV = "_".join(("ROS", "LOCALHOST", "ONLY"))

# Assembled from parts so repository-wide git grep checks for removed tokens stay at zero hits.
FORBIDDEN_COMPOSE_TOKENS = (
    "_".join(("FASTRTPS", "WHITELIST", "INTERFACES")),
    "_".join(("ROS", "LOG", "SEVERITY", "THRESHOLD")),
    "_".join(("ROS", "DISCOVERY", "SERVER")),
    "_".join(("DISCOVERY", "SERVER")),
    # rmw_fastrtps (Humble) appends UDP + SHM transports after the XML profile when this is 1 (participant.cpp).
    LOCALHOST_ONLY_ENV,
    "_".join(("RMW", "FASTRTPS", "USE", "QOS", "FROM", "XML")),
    "-".join(("pixhawk", "usb")),
    "-".join(("pixhawk", "telem2")),
    "_".join(("PIXHAWK", "USB")),
    "26" + "ac",
)

# Runtime output directories created on demand by colcon or container processes.
RUNTIME_OUTPUT_DIRS = {"build", "install", "logs"}


def _all_compose_files():
    files = sorted((REPO / "docker").glob("*/*compose*.yml"))
    assert files, "no compose files found under docker/"
    return files


def _env_dict(svc):
    env = svc.get("environment") or {}
    if isinstance(env, dict):
        return {str(k): "" if v is None else str(v) for k, v in env.items()}
    out = {}
    for item in env:
        s = str(item)
        if "=" in s:
            k, v = s.split("=", 1)
            out[k] = v
        else:
            out[s] = ""
    return out


def _cmd_text(svc):
    cmd = svc.get("command")
    if cmd is None:
        return ""
    if isinstance(cmd, list):
        return " ".join(str(x) for x in cmd)
    return str(cmd)


def _is_ros_or_dds_service(svc):
    env = _env_dict(svc)
    cmd = _cmd_text(svc)
    return (
        "RMW_IMPLEMENTATION" in env
        or "ROS_DOMAIN_ID" in env
        or "ros2 " in cmd
        or cmd.startswith("ros2")
        or "MicroXRCEAgent" in cmd
        or "camera_object_detector.py" in cmd
    )


def test_no_forbidden_dds_or_usb_tokens_in_compose_files():
    for path in _all_compose_files():
        text = path.read_text(encoding="utf-8")
        for token in FORBIDDEN_COMPOSE_TOKENS:
            assert token not in text, f"{path.relative_to(REPO)} still contains forbidden token {token!r}"


class _ComposeLoader(yaml.SafeLoader):
    """safe_load plus Compose's !reset / !override tags (docker/ci overrides)."""


def _compose_tag(loader, node):
    if isinstance(node, yaml.SequenceNode):
        return loader.construct_sequence(node)
    if isinstance(node, yaml.MappingNode):
        return loader.construct_mapping(node)
    return loader.construct_scalar(node) or None


_ComposeLoader.add_constructor("!reset", _compose_tag)
_ComposeLoader.add_constructor("!override", _compose_tag)


def _load_compose(path):
    return yaml.load(path.read_text(encoding="utf-8"), Loader=_ComposeLoader) or {}


def _profile_mount(svc, base_dir):
    for vol in svc.get("volumes") or []:
        if isinstance(vol, dict) and vol.get("target") == DDS_PROFILE_TARGET:
            return vol
        if isinstance(vol, str) and vol.split(":")[1:2] == [DDS_PROFILE_TARGET]:
            return {"type": "bind", "source": vol.split(":")[0], "short": True}
    return None


def test_dds_profile_is_udp_loopback_only_without_shm():
    import xml.etree.ElementTree as ET

    ns = {"f": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}
    root = ET.parse(DDS_PROFILE).getroot()
    descriptors = root.findall("f:transport_descriptors/f:transport_descriptor", ns)
    assert descriptors, "profile defines no transport"
    ids = set()
    for d in descriptors:
        assert d.findtext("f:type", namespaces=ns) == "UDPv4", "only UDPv4 transports (no SHM, TCP or UDPv6)"
        allowed = [a.text.strip() for a in d.findall("f:interfaceWhiteList/f:address", ns)]
        assert allowed == ["127.0.0.1"], f"transport must be whitelisted to 127.0.0.1 only, got {allowed}"
        ids.add(d.findtext("f:transport_id", namespaces=ns))
    participants = root.findall("f:participant", ns)
    defaults = [p for p in participants if p.get("is_default_profile") == "true"]
    assert len(defaults) == 1, "exactly one default participant profile"
    rtps = defaults[0].find("f:rtps", ns)
    assert rtps.findtext("f:useBuiltinTransports", namespaces=ns) == "false", "builtin transports (UDP any + SHM) must be off"
    used = {u.text for u in rtps.findall("f:userTransports/f:transport_id", ns)}
    assert used and used <= ids


def test_every_ros2_service_uses_the_one_dds_profile_and_host_ipc():
    checked = 0
    for subdir in ("prod", "dev", "ci"):
        for path in sorted((REPO / "docker" / subdir).glob("*compose*.yml")):
            data = _load_compose(path)
            for name, svc in (data.get("services") or {}).items():
                if not _is_ros_or_dds_service(svc):
                    continue
                checked += 1
                rel = f"{path.relative_to(REPO)}:{name}"
                env = _env_dict(svc)
                assert env.get(PROFILES_ENV) == DDS_PROFILE_TARGET, f"{rel} must set {PROFILES_ENV}={DDS_PROFILE_TARGET}"
                assert LOCALHOST_ONLY_ENV not in env, f"{rel} must not set {LOCALHOST_ONLY_ENV} (adds SHM back)"
                assert env.get("RMW_IMPLEMENTATION") == "rmw_fastrtps_cpp", f"{rel} missing rmw_fastrtps_cpp"
                mount = _profile_mount(svc, path.parent)
                assert mount is not None, f"{rel} does not mount the DDS profile at {DDS_PROFILE_TARGET}"
                assert not mount.get("short"), f"{rel}: use the long bind syntax (a short one creates a dir if missing)"
                assert mount.get("type") == "bind" and mount.get("read_only") is True, f"{rel}: profile mount must be a read-only bind"
                assert (mount.get("bind") or {}).get("create_host_path") is False, f"{rel}: set bind.create_host_path: false"
                # docker/ci overrides resolve relative to the first compose file (docker/prod).
                assert (path.parent / mount["source"]).resolve() == DDS_PROFILE, f"{rel} mounts {mount['source']}, not {DDS_PROFILE}"
                if subdir != "ci":
                    assert svc.get("ipc") == "host", f"{rel} missing ipc: host"
                    assert svc.get("network_mode") == "host", f"{rel} missing network_mode: host"
    assert checked >= 30

    web = _load_compose(REPO / "docker" / "prod" / "docker-compose.web.yml")
    for name, svc in (web.get("services") or {}).items():
        assert "apt-get" not in _cmd_text(svc), f"prod {name} must not run apt-get at container start"


def _last_shell_command(script):
    """Last command of a `bash -c` script, continuation lines joined and comments dropped."""
    lines = [ln.split(" #")[0].rstrip() for ln in script.replace("\\\n", " ").splitlines()]
    lines = [ln.strip() for ln in lines if ln.strip() and not ln.strip().startswith("#")]
    return lines[-1] if lines else ""


def test_every_ros_service_stops_cleanly_on_docker_stop():
    """docker stop must end every ROS container with exit 0 inside the 10 s stop timeout.

    `ros2 run` is a Python wrapper that, as PID 1, ignores SIGTERM and doesn't forward it: Docker SIGKILLs after 10 s
    (exit 137) and px4_ros2 modes never unregister. So: `init: true`, and the command execs the node itself.
    `ros2 launch` exits 137 on SIGTERM but 0 on SIGINT; MicroXRCEAgent has no handler, so it runs under a trap.
    """
    base = {}
    for path in sorted((REPO / "docker" / "prod").glob("*compose*.yml")):
        base.update(_load_compose(path).get("services") or {})
    checked = 0
    for subdir in ("prod", "dev", "ci"):
        for path in sorted((REPO / "docker" / subdir).glob("*compose*.yml")):
            for name, svc in (_load_compose(path).get("services") or {}).items():
                if not _is_ros_or_dds_service(svc):
                    continue
                rel = f"{path.relative_to(REPO)}:{name}"
                # docker/ci only overrides docker/prod: init and stop_signal come from there.
                eff = {**base.get(name, {}), **svc} if subdir == "ci" else svc
                if "hardware" in (eff.get("profiles") or []):
                    continue
                checked += 1
                assert eff.get("init") is True, f"{rel}: set init: true"
                cmd = eff.get("command")
                assert cmd, f"{rel}: needs an explicit command (the images' default is an idle shell)"
                text = _cmd_text(eff)
                assert "ros2 run" not in text and not (isinstance(cmd, list) and cmd[:2] == ["ros2", "run"]), (
                    f"{rel}: exec the node binary, not `ros2 run`"
                )
                if "ros2 launch" in text or (isinstance(cmd, list) and cmd[:2] == ["ros2", "launch"]):
                    assert eff.get("stop_signal") == "SIGINT", f"{rel}: ros2 launch needs stop_signal: SIGINT"
                if "MicroXRCEAgent" in text:
                    assert "trap " in text and "exit 0" in text, f"{rel}: run MicroXRCEAgent under the SIGTERM trap"
                    continue
                if isinstance(cmd, list) and cmd[0] == "bash":
                    last = _last_shell_command(cmd[-1])
                    assert last.startswith("exec "), f"{rel}: the shell must exec the node (last command: {last!r})"
    assert checked >= 30


def test_sim_run_sh_uses_the_same_dds_profile_for_every_ros_unit():
    text = RUN_SH.read_text(encoding="utf-8")
    assert f"export {LOCALHOST_ONLY_ENV}" not in text and f"{LOCALHOST_ONLY_ENV}=1" not in text
    m = re.search(r"^dds_localhost\(\) \{\n(.*?)^\}", text, re.M | re.S)
    assert m, "run.sh must define dds_localhost()"
    fn = m.group(1)
    assert f"{PROFILES_ENV}=$REPO_DIR/config/dds/fastdds_localhost.xml" in fn
    assert "RMW_IMPLEMENTATION=rmw_fastrtps_cpp" in fn
    assert f"unset {LOCALHOST_ONLY_ENV}" in fn
    assert "exit 1" in fn, "run.sh must refuse to start a ROS unit without the profile"

    blocks = {}
    cur_name, cur_lines = None, []
    for ln in text.splitlines():
        m = re.match(r"^\s{2}([a-z0-9_]+)\)", ln)
        if m:
            cur_name = m.group(1)
            cur_lines = []
        if cur_name is not None:
            cur_lines.append(ln)
            if ";;" in ln:
                blocks[cur_name] = "\n".join(cur_lines)
                cur_name = None

    ros_units = {name for name, body in blocks.items() if "SIM_ROS_SETUP" in body}
    assert ros_units >= {"bridge", "geofence", "spooler", "traffic", "home"}
    for comp in sorted(ros_units):
        body = blocks[comp]
        assert body.index("dds_localhost") < body.index("exec "), f"run.sh {comp}) must call dds_localhost before exec"


def _ros_arg(cmd, name):
    """Value of `-p name:=value` / `-r name:=value` in a list or shell command, else None."""
    m = re.search(rf"(?:^|[\s\"']){re.escape(name)}:=([^\s\"',\\]+)", cmd)
    return m.group(1) if m else None


def test_prod_runs_the_object_detector_for_lz_assessor():
    """Without a detector lz_assessor has no /<drone>/detections and every landing is "not checked"."""
    prod = _load_compose(REPO / "docker" / "prod" / "docker-compose.yml")
    services = prod.get("services") or {}
    for name, svc in services.items():
        assert svc.get("restart") == "unless-stopped", f"prod {name} must restart: unless-stopped"

    det = services.get("object_detector")
    assert det is not None, "docker/prod/docker-compose.yml has no object_detector service"
    assert det.get("ipc") == "host" and det.get("network_mode") == "host"
    assert not det.get("privileged"), "object_detector needs no privileged mode (USB bus + cgroup rule for the Coral)"
    assert det["build"]["dockerfile"] == "docker/prod/object_detector.Dockerfile"
    assert _profile_mount(det, REPO / "docker" / "prod") is not None

    # Prod bakes code and models into the image: no repo source mounts (only the DDS profile and the USB bus).
    for vol in det.get("volumes") or []:
        src = vol.get("source", "") if isinstance(vol, dict) else str(vol).split(":", 1)[0]
        assert src in ("../../config/dds/fastdds_localhost.xml", "/dev/bus/usb"), f"prod object_detector mounts {src}"
    # Coral (optional): same mechanism as docker/dev/docker-compose.object_detector.yml.
    assert "c 189:* rmw" in (det.get("device_cgroup_rules") or [])

    det_cmd = _cmd_text(det)
    assert "camera_object_detector.py" in det_cmd
    drone = _ros_arg(det_cmd, "drone_name")
    assert drone, "object_detector must set drone_name"

    # lz_assessor subscribes to /<its drone_name>/detections, which the detector publishes for its drone_name.
    assert _ros_arg(_cmd_text(services["lz_assessor"]), "drone_name") == drone
    # Same camera mount pitch as the landing node.
    pitch = _ros_arg(det_cmd, "camera_pitch_deg")
    assert pitch and pitch == _ros_arg(_cmd_text(services["landing"]), "camera_pitch_deg")

    # The camera topic it reads is the one camera_service publishes, in an encoding it accepts (rgb8/bgr8).
    cam_topic = _ros_arg(det_cmd, "camera_topic") or f"/{drone}/camera"
    cam = services["camera_service"]
    cam_cmd = _cmd_text(cam)
    assert _ros_arg(cam_cmd, "/camera/image_raw") == cam_topic, f"camera_service must publish {cam_topic}"
    fmt = re.search(r"\$\{VIDEO_FORMAT:-([A-Z0-9]+)\}", " ".join(str(e) for e in cam.get("environment") or []))
    assert fmt and fmt.group(1) in ("RGB888", "BGR888"), "camera_ros publishes XRGB8888 as bgra8, which the detector drops"

    dockerfile = (REPO / "docker" / "prod" / "object_detector.Dockerfile").read_text(encoding="utf-8")
    assert "COPY src/object_detector/camera_object_detector.py" in dockerfile
    assert "src/drone_interfaces" in dockerfile, "the detector needs drone_interfaces for the pose at frame time"
    for model in ("ssd_mobilenet_v2_coco_quant_postprocess_edgetpu.tflite", "coco_labels.txt"):
        assert model in dockerfile, f"object_detector image is missing {model}"
    # the CPU model isn't in git: fetched with its pinned SHA-256 (scripts/ci/test_fetch_models.py)
    assert "fetch_models.sh /workspace/models" in dockerfile and "models/models.lock" in dockerfile
    assert dockerfile.count("sha256sum -c") >= 2, "every download in the detector image is pinned by SHA-256 (deb, wheel)"


def test_dev_containers_leave_no_root_owned_files_in_the_repo():
    """Root-owned build/, install/ or frontend dist/ in the bind-mounted repo break host builds (EACCES)."""
    frontend_df = (REPO / "docker" / "dev" / "frontend.dev.Dockerfile").read_text(encoding="utf-8")
    users = re.findall(r"^USER\s+(\S+)", frontend_df, re.M)
    assert users and users[-1] not in ("root", "0"), "the frontend image must run as the unprivileged node user"
    assert frontend_df.index("USER") < frontend_df.index("npm ci"), "node_modules must be created by that user"

    colcon_services = 0
    for path in sorted((REPO / "docker" / "dev").glob("*compose*.yml")):
        for name, svc in (_load_compose(path).get("services") or {}).items():
            cmd = _cmd_text(svc)
            if "colcon build" not in cmd:
                continue
            colcon_services += 1
            rel = f"{path.relative_to(REPO)}:{name}"
            assert "flock build/" in cmd, f"{rel}: colcon in the shared workspace must hold the build lock"
            assert re.search(r"chown -R \S+ build install", cmd), f"{rel}: must chown build/ install/ after colcon"
    assert colcon_services >= 3


def _listen_ports(cmd):
    """Host ports a (network_mode: host) service binds, from its command: ROS `port:=N` (web_video_server,
    rosbridge), mavlink_hub `--listen host:N` and pymavlink `udpin:host:N`. ${VAR:-default} counts as the default."""
    text = _cmd_text({"command": cmd})
    ports = [int(m) for m in re.findall(r"\bport:=(?:\$\{\w+:-)?(\d+)", text)]
    ports += [int(m) for m in re.findall(r"--listen\s+[\d.]+:(\d+)", text)]
    ports += [int(m) for m in re.findall(r"udpin:[\d.]+:(\d+)", text)]
    return ports


def test_prod_host_ports_are_unique():
    """Every prod service runs with host networking, so two binding one port means one of them fails to start (once
    camera_service and video_stream both ran a web_video_server on 8080). The drone's ports: 8080 camera stream
    (video_stream), 9090 rosbridge; MAVLink hub 14550 and its local peers 14540-14543."""
    owners = {}
    for path in sorted((REPO / "docker" / "prod").glob("*compose*.yml")):
        for name, svc in (_load_compose(path).get("services") or {}).items():
            text = _cmd_text(svc)
            if "web_video_server" in text or "rosbridge" in text:
                assert "port:=" in text, f"{name}: give the server port explicitly (web_video_server defaults to 8080)"
            for port in _listen_ports(svc.get("command")):
                owners.setdefault(port, []).append(f"{path.name}:{name}")
    dup = {p: o for p, o in owners.items() if len(o) > 1}
    assert not dup, f"host ports bound by more than one service: {dup}"
    assert owners[8080] == ["docker-compose.web.yml:video_stream"] and owners[9090] == ["docker-compose.web.yml:rosbridge_server"]
    assert {14540, 14541, 14542, 14543, 14550} <= set(owners)


def test_prod_camera_defaults_feed_the_landing_check():
    """The camera's compose defaults must let the occupancy rule confirm a person from the standoff, with no .env.

    Once 320x240 at 1 fps (a person ~2 px wide, at most 4 frames per confirm window) and the VIDEO_* values were
    interpolated by compose into the command, so without a .env camera_ros got empty width / format."""
    import importlib.util

    spec = importlib.util.spec_from_file_location("lz_rules", REPO / "src" / "object_detector" / "lz_rules.py")
    lz_rules = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(lz_rules)
    services = _load_compose(REPO / "docker" / "prod" / "docker-compose.yml")["services"]
    cam = services["camera_service"]
    env = {k: re.fullmatch(r"\$\{\w+:-(.*)\}", v).group(1) for k, v in _env_dict(cam).items() if k.startswith("VIDEO_")}
    cmd = _cmd_text(cam)
    assert "${VIDEO_" not in cmd and "$$VIDEO_WIDTH" in cmd and "$$VIDEO_FORMAT" in cmd, "read VIDEO_* at container start"
    assert "FrameDurationLimits:=[$$frame_us,$$frame_us]" in cmd and "$$((1000000 / VIDEO_FRAMERATE))" in cmd
    assert env["VIDEO_FORMAT"] in ("RGB888", "BGR888")
    # pixels per metre at the standoff (~35 m slant) must be at least the validated 1280 px sim camera's
    assert int(env["VIDEO_WIDTH"]) >= 1280
    # sim hit rate for a person at 30 m: ~1 in 3 analysed frames; expected hits in the confirm window >= CONFIRM_HITS
    fps = float(env["VIDEO_FRAMERATE"])
    assert fps * lz_rules.CONFIRM_WINDOW / 3 >= lz_rules.CONFIRM_HITS, fps
    det = _cmd_text(services["object_detector"])
    assert [_ros_arg(det, k) for k in ("tile_size", "tile_top", "tile_bottom")] == ["200", "0.25", "0.8"]


def test_all_compose_bind_mounts_and_dockerfiles_exist():
    for path in _all_compose_files():
        if path.parent.name == "ci":
            # CI overrides layer onto docker/prod compose files and carry no standalone build contexts.
            continue
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        base_dir = path.parent
        for name, svc in (data.get("services") or {}).items():
            rel = f"{path.relative_to(REPO)}:{name}"
            build = svc.get("build")
            if isinstance(build, str):
                ctx = (base_dir / build).resolve()
                assert (ctx / "Dockerfile").is_file(), f"{rel} missing Dockerfile in {ctx}"
            elif isinstance(build, dict) and build.get("dockerfile"):
                ctx = (base_dir / (build.get("context") or ".")).resolve()
                df = ctx / build["dockerfile"]
                assert df.is_file(), f"{rel} references missing dockerfile {df}"

            for vol in svc.get("volumes") or []:
                src = vol.get("source", "") if isinstance(vol, dict) else str(vol).split(":", 1)[0]
                if not (src.startswith("./") or src.startswith("../")):
                    continue
                target = (base_dir / src).resolve()
                if target.name in RUNTIME_OUTPUT_DIRS:
                    assert target.parent.is_dir(), f"{rel} parent dir missing for {src}"
                else:
                    assert target.exists(), f"{rel} bind-mount source {src} ({target}) does not exist"


def test_compose_px4_devices_match_udev_rules_symlinks():
    assert UDEV_RULES.is_file(), "config/udev/99-droneos-px4.rules is missing"
    rules_text = UDEV_RULES.read_text(encoding="utf-8")
    udev_symlinks = {f"/dev/{m}" for m in re.findall(r'SYMLINK\+="([^"]+)"', rules_text)}
    assert {"/dev/px4-dds", "/dev/px4-mavlink", "/dev/px4-usb"} <= udev_symlinks

    seen_px4_devs = set()
    for path in _all_compose_files():
        if path.parent.name == "ci":
            continue
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        for name, svc in (data.get("services") or {}).items():
            rel = f"{path.relative_to(REPO)}:{name}"
            for raw_dev in svc.get("devices") or []:
                dev_str = str(raw_dev)
                assert "/dev/ttyACM" not in dev_str, f"{rel} maps USB CDC ACM device {dev_str}"
                assert "/dev/px4-usb" not in dev_str, f"{rel} maps bench-only /dev/px4-usb"
                for m in re.findall(r"/dev/px4-[A-Za-z0-9_-]+", dev_str):
                    seen_px4_devs.add(m)
                    assert m in udev_symlinks, f"{rel} maps {m}, which is not defined in {UDEV_RULES.name}"

    assert seen_px4_devs == {"/dev/px4-dds", "/dev/px4-mavlink"}


@pytest.mark.skipif(shutil.which("docker") is None, reason="docker CLI not installed")
def _depends_on(svc):
    dep = svc.get("depends_on") or []
    return set(dep) if isinstance(dep, (list, dict)) else set()


# What talks to PX4 through the uXRCE agent and must stop before it: drone_core, and the px4_ros2 external modes,
# whose node unregisters its mode from PX4 on the way out (~Registration).
PX4_CLIENT_BINARIES = ("lib/drone_core/drone_core", "lib/drone_patrol/patrol_node", "lib/drone_landing/landing_node")


@pytest.mark.parametrize("stack", ["dev", "prod"])
def test_px4_clients_stop_before_the_uxrce_agent(stack):
    """`docker compose stop` stops a service before what it depends on. If micro_agent goes first, PATROL's and
    LZ_CHECK's unregister never reaches PX4, which keeps the modes listed until its own timeout."""
    services = {}
    for path in sorted((REPO / "docker" / stack).glob("*compose*.yml")):
        services.update(_load_compose(path).get("services") or {})
    assert "micro_agent" in services
    clients = [n for n, svc in services.items() if any(b in _cmd_text(svc) for b in PX4_CLIENT_BINARIES)]
    assert len(clients) >= (9 if stack == "dev" else 3), clients
    for name in clients:
        assert "micro_agent" in _depends_on(services[name]), f"{stack}:{name}: depends_on micro_agent (stop order)"


def test_no_container_installs_packages_at_start():
    """A container that runs apt/pip/npm install in its command needs the network on every start and drifts with
    the mirrors: install in the image instead (dev rosbridge used to apt-get install rosbridge_suite at start)."""
    for path in _all_compose_files():
        for name, svc in (_load_compose(path).get("services") or {}).items():
            text = _cmd_text(svc)
            for word in ("apt-get", "apt ", "pip install", "pip3 install", "npm install", "npm ci"):
                assert word not in text, f"{path.relative_to(REPO)}:{name}: `{word}` at start; install it in the image"


@pytest.mark.skipif(shutil.which("docker") is None, reason="docker CLI not installed")
def test_docker_compose_config_validates():
    env = {
        **{k: v for k, v in os.environ.items() if k != "SIM_HOST"},
        "DRONE_CORE_GIT_SHA": "0123456789ab",
    }
    stacks = [
        ["docker/prod/docker-compose.yml", "docker/prod/docker-compose.web.yml"],
        [
            "docker/prod/docker-compose.yml",
            "docker/prod/docker-compose.web.yml",
            "docker/ci/docker-compose.ci.yml",
        ],
        ["docker/dev/docker-compose.dev.yml"],
        [
            "docker/dev/docker-compose.dev.yml",
            "docker/dev/docker-compose.drone2.yml",
            "docker/dev/docker-compose.drone3.yml",
        ],
        ["docker/dev/docker-compose.dev.yml", "docker/dev/docker-compose.patrol.yml"],
        ["docker/dev/docker-compose.dev.yml", "docker/dev/docker-compose.landing.yml"],
        ["docker/dev/docker-compose.object_detector.yml"],
    ]
    for files in stacks:
        cmd = ["docker", "compose"]
        for f in files:
            cmd.extend(["-f", str(REPO / f)])
        cmd.append("config")
        cmd.append("-q")
        r = subprocess.run(cmd, env=env, capture_output=True, text=True)
        assert r.returncode == 0, f"{files}: {r.stderr}"


def test_dev_compose_fresh_clone_invariants():
    """Dev compose must start on a fresh clone without SIM_HOST, Pi camera devices, rosbridge races, or missing dist."""
    dev = _load_compose(REPO / "docker" / "dev" / "docker-compose.dev.yml")
    services = dev.get("services") or {}

    camera_proxy = services["camera_proxy"]
    assert "vps" in (camera_proxy.get("profiles") or []), "camera_proxy must be gated behind the vps profile"
    upstream = _env_dict(camera_proxy).get("CAMERA_UPSTREAM_HOST", "")
    assert ":?" not in upstream and ":-" in upstream, "camera_proxy must default SIM_HOST rather than failing config"

    camera_service = services["camera_service"]
    assert "hardware" in (camera_service.get("profiles") or []), "camera_service must be gated behind hardware profile"

    rb_cmd = _cmd_text(services["rosbridge"])
    for setup_file in (
        "/root/ws_droneOS/install/setup.bash",
        "/root/ws_droneOS/install/drone_interfaces/share/drone_interfaces/local_setup.bash",
        "/root/ws_droneOS/install/drone_interfaces/share/colcon-core/packages/drone_interfaces",
        "/root/ws_droneOS/install/px4_msgs/share/px4_msgs/local_setup.bash",
        "/root/ws_droneOS/install/px4_msgs/share/colcon-core/packages/px4_msgs",
    ):
        assert setup_file in rb_cmd, f"dev rosbridge must wait for {setup_file}"
        assert rb_cmd.index(setup_file) < rb_cmd.index("exec ros2 launch"), (
            f"dev rosbridge must verify {setup_file} before exec ros2 launch"
        )
    assert "2>/dev/null || true" not in rb_cmd, "dev rosbridge must not ignore missing workspace setup.bash"
    assert "trap " in rb_cmd and "trap - INT TERM" in rb_cmd, "dev rosbridge wait loop must trap and clear INT/TERM"

    fe_cmd = _cmd_text(services["frontend"])
    assert "dist/index.html" in fe_cmd and "npm run build" in fe_cmd, (
        "dev frontend must build dist/index.html when missing on a fresh clone"
    )
    assert "exec node server.js" in fe_cmd, "dev frontend must exec node server.js"
    assert fe_cmd.index("npm run build") < fe_cmd.index("exec node server.js")


@pytest.mark.skipif(shutil.which("docker") is None, reason="docker CLI not installed")
def test_ci_smoke_stack_starts_every_prod_service_with_the_dds_profile():
    """compose_dds_smoke.sh runs `up -d --no-build` on prod + web + ci: a prod service that builds its own image and
    has no image in the ci override can't start there. `volumes: !reset [...]` drops the list (only !override
    replaces it), which once left drone_core without the DDS profile, on Fast DDS's default transports."""
    import json

    env = {**os.environ, "DRONE_CORE_GIT_SHA": "0123456789ab"}
    files = ["docker/prod/docker-compose.yml", "docker/prod/docker-compose.web.yml", "docker/ci/docker-compose.ci.yml"]
    cmd = ["docker", "compose"] + [x for f in files for x in ("-f", str(REPO / f))] + ["config", "--format", "json"]
    r = subprocess.run(cmd, env=env, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    services = json.loads(r.stdout)["services"]
    built = {"drone_core": "droneos-ci-core", "micro_agent": "droneos-ci-agent", "object_detector": "droneos-ci-detector"}
    smoke = (REPO / "scripts" / "ci" / "compose_dds_smoke.sh").read_text(encoding="utf-8")
    assert f"build {' '.join(built)}" in smoke, "the smoke script must build every image the ci stack uses"
    prod = set(_load_compose(REPO / files[0])["services"]) | set(_load_compose(REPO / files[1])["services"])
    # `config` leaves out services of profiles that aren't enabled: only the camera needs the "hardware" profile
    assert prod - set(services) == {"camera_service"}, prod - set(services)
    for name, svc in services.items():
        image = svc.get("image", "")
        assert image.split(":")[0] in built.values(), f"{name}: no smoke image ({image!r})"
        if "build" in svc:
            assert name in built and image.startswith(built[name] + ":"), f"{name}: builds in the smoke run"
        targets = [v.get("target") for v in svc.get("volumes") or []]
        assert DDS_PROFILE_TARGET in targets, f"{name}: DDS profile not mounted in the smoke stack ({targets})"


@pytest.mark.skipif(shutil.which("shellcheck") is None, reason="shellcheck not installed")
def test_compose_smoke_script_is_shellcheck_clean():
    smoke = REPO / "scripts" / "ci" / "compose_dds_smoke.sh"
    if smoke.is_file():
        r = subprocess.run(["shellcheck", str(smoke)], capture_output=True, text=True)
        assert r.returncode == 0, r.stdout
