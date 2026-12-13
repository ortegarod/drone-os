"""PX4 patches the sim may apply stay in PX4's SITL-only code: never a check, an estimator or a driver.

On PX4 v1.18.0 the sim needs none: the POSIX hrt callout race (hrt_callout_requeue.patch) is fixed upstream by
9b62a1701d (recursive hrt lock held across the callout, platforms/posix/src/px4/common/drv_hrt.cpp:84-91, :436-449);
gz SITL no longer runs sensor_gps_sim (GPS comes from the gz navsat sensor with PX4's own time-correlated noise,
GZBridge.cpp) and sensor_mag_sim runs only with SENS_EN_MAGSIM=1 (px4-rc.gzsim:219-224), so sensor_sim_noise.patch has
nothing left to fix; the x500 IMU no longer models a random-walk bias (gz models 1a73e1f), so
x500_accel_bias_drift.patch is gone too. The directories may hold a future patch; these tests keep it SITL-only."""

from pathlib import Path

SIM_DIR = Path(__file__).resolve().parent.parent
PATCH_DIR = SIM_DIR / "px4_patches"
GZ_MODEL_PATCH_DIR = SIM_DIR / "gz_model_patches"
PREPARE_ASSETS = SIM_DIR / "scripts" / "prepare_assets.sh"
# src/modules/simulation/ is built only with CONFIG_COMMON_SIMULATION (SITL boards); platforms/posix/ is the POSIX
# platform layer (SITL), which NuttX flight controllers such as the X500's Pixhawk never build
SITL_ONLY = ("src/modules/simulation/", "platforms/posix/")


def _touched(patch):
    return [ln.split(" b/", 1)[1] for ln in patch.read_text(encoding="utf-8").splitlines() if ln.startswith("diff --git ")]


def test_px4_patches_only_touch_simulation_modules():
    for p in sorted(PATCH_DIR.glob("*.patch")):
        files = _touched(p)
        assert files, p.name
        for f in files:
            assert f.startswith(SITL_ONLY), (p.name, f)


def test_gz_model_patches_only_touch_gz_models():
    for p in sorted(GZ_MODEL_PATCH_DIR.glob("*.patch")):
        files = _touched(p)
        assert files, p.name
        for f in files:
            assert f.startswith("models/"), (p.name, f)


def test_upstream_fixed_patches_are_not_carried():
    names = {p.name for p in PATCH_DIR.glob("*.patch")} | {p.name for p in GZ_MODEL_PATCH_DIR.glob("*.patch")}
    assert not names & {"hrt_callout_requeue.patch", "sensor_sim_noise.patch", "x500_accel_bias_drift.patch"}


def test_prepare_assets_tolerates_empty_patch_dirs():
    # without nullglob an empty directory hands the literal "*.patch" to git apply, which fails under set -e
    assert "shopt -s nullglob" in PREPARE_ASSETS.read_text(encoding="utf-8")
