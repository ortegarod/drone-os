"""The X500 flies stock PX4 v1.18.0: DroneOS carries no flight-firmware patch.

The uXRCE-DDS reconnect patch DroneOS carried on v1.15.4 (config/px4/patches/uxrce_dds_client_reconnect.patch) is not
part of the v1.18 firmware path: v1.18 bounds the time-sync wait (TIMESYNC_MAX_TIMEOUTS,
src/modules/uxrce_dds_client/uxrce_dds_client.cpp:54, :343-368), retries a failed session setup instead of ending the
module (:627-652) and resets the subscriptions per session (dds_topics.h.em:118-126)."""

import json
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
PREPARE_ASSETS = REPO / "config" / "sim" / "scripts" / "prepare_assets.sh"
DEPLOYMENT_DOC = REPO / "docs" / "content" / "docs" / "getting-started" / "pixhawk_drone_deployment.mdx"
RELEASE = REPO / "config" / "bvlos_release.json"


def test_no_flight_firmware_patches():
    patch_dir = REPO / "config" / "px4" / "patches"
    assert not patch_dir.exists() or not any(patch_dir.iterdir())


def test_sim_setup_applies_no_flight_patches():
    assert "config/px4/patches" not in PREPARE_ASSETS.read_text(encoding="utf-8")


def test_release_pins_stock_v1_18_0():
    assert json.loads(RELEASE.read_text(encoding="utf-8"))["px4_firmware_version"] == "1.18.0"


def test_deployment_doc_flashes_the_stock_release():
    text = DEPLOYMENT_DOC.read_text(encoding="utf-8")
    assert "v1.18.0" in text
    assert "config/px4/patches" not in text
