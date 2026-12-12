"""The PX4 patches the sim applies stay in PX4's SITL-only code: never a check, an estimator or a driver."""

from pathlib import Path

PATCH_DIR = Path(__file__).resolve().parent.parent / "px4_patches"
# src/modules/simulation/ is built only with CONFIG_COMMON_SIMULATION (SITL boards); platforms/posix/ is the POSIX
# platform layer (SITL), which NuttX flight controllers such as the X500's Pixhawk never build
SITL_ONLY = ("src/modules/simulation/", "platforms/posix/")


def _touched(patch):
    return [ln.split(" b/", 1)[1] for ln in patch.read_text(encoding="utf-8").splitlines() if ln.startswith("diff --git ")]


def test_patches_only_touch_simulation_modules():
    patches = sorted(PATCH_DIR.glob("*.patch"))
    assert patches
    for p in patches:
        files = _touched(p)
        assert files, p.name
        for f in files:
            assert f.startswith(SITL_ONLY), (p.name, f)


def test_sensor_noise_patch_keeps_reported_accuracy():
    text = (PATCH_DIR / "sensor_sim_noise.patch").read_text(encoding="utf-8")
    removed = [ln for ln in text.splitlines() if ln.startswith("-") and not ln.startswith("---")]
    # eph/epv/speed accuracy stay as PX4 reports them: EKF weighting and the flight-report AMSL band use them
    assert not any(k in ln for ln in removed for k in ("eph", "epv", "s_variance"))


def test_hrt_patch_only_guards_the_periodic_requeue():
    text = (PATCH_DIR / "hrt_callout_requeue.patch").read_text(encoding="utf-8")
    assert _touched(PATCH_DIR / "hrt_callout_requeue.patch") == ["platforms/posix/src/px4/common/drv_hrt.cpp"]
    removed = [ln[1:].strip() for ln in text.splitlines() if ln.startswith("-") and not ln.startswith("---")]
    # hrt timing is unchanged: a periodic callout is still re-entered at deadline + period, only never twice
    assert removed == ["if (call->period != 0) {"]
    assert "+\t\tif (call->period != 0 && !hrt_call_queued(call)) {" in text
