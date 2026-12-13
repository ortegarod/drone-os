"""PX4's own configuration in the fleet API: failsafe actions, battery thresholds and limits from live params,
landed-state fields, command limits, and the link-loss window of the flight report."""

import os

os.environ["FLEET_API_NO_AUTOSTART"] = "1"

import pytest
from fastapi.testclient import TestClient

import app as appmod
import fleet as fleetmod
import flights
from test_app import FakeFleet, FakePlugins

R = {"Authorization": "Bearer tr"}

LIVE = {"NAV_DLL_ACT": 2, "COM_DL_LOSS_T": 10, "COM_FAIL_ACT_T": 5.0, "COM_RC_IN_MODE": 3, "NAV_RCL_ACT": 2,
        "COM_RCL_EXCEPT": 0, "COM_LOW_BAT_ACT": 3, "BAT_LOW_THR": 0.15, "BAT_CRIT_THR": 0.07, "BAT_EMERGEN_THR": 0.05,
        "GF_ACTION": 3, "GF_MAX_HOR_DIST": 300.0, "GF_MAX_VER_DIST": 50.0, "COM_FLT_TIME_MAX": -1,
        "COM_DLL_EXCEPT": 0, "MPC_XY_CRUISE": 8.0}


def _fs(params, trigger):
    return next(x for x in fleetmod.px4_failsafe_summary(params) if x["trigger"] == trigger)


def test_px4_failsafe_summary_all_nav_dll_act_values():
    want = {
        0: ("None", "Disabled: PX4 does nothing on link loss (NAV_DLL_ACT=0)"),
        1: ("Hold", "No GCS heartbeat for 10 s (COM_DL_LOSS_T) → Hold (NAV_DLL_ACT=1); not while landing"),
        2: ("Return", "No GCS heartbeat for 10 s (COM_DL_LOSS_T) → Hold 5 s (COM_FAIL_ACT_T) → Return (NAV_DLL_ACT=2)"
                      "; not while landing"),
        3: ("Land", "No GCS heartbeat for 10 s (COM_DL_LOSS_T) → Hold 5 s (COM_FAIL_ACT_T) → Land (NAV_DLL_ACT=3)"
                    "; not while landing"),
        5: ("Terminate", "No GCS heartbeat for 10 s (COM_DL_LOSS_T) → Terminate: motors off, vehicle falls "
                         "(NAV_DLL_ACT=5); not while landing"),
        6: ("Disarm", "No GCS heartbeat for 10 s (COM_DL_LOSS_T) → Disarm (NAV_DLL_ACT=6); not while landing"),
    }
    for val, (action, text) in want.items():
        e = _fs({**LIVE, "NAV_DLL_ACT": val}, "link_loss")
        assert (e["known"], e["action"], e["text"]) == (True, action, text), val
        assert e["params"] == {"NAV_DLL_ACT": val, "COM_DL_LOSS_T": 10.0, "COM_FAIL_ACT_T": 5.0, "COM_DLL_EXCEPT": 0.0}
    # Not reported: unknown, never a guessed action
    for params in (None, {}, {k: v for k, v in LIVE.items() if k != "NAV_DLL_ACT"}):
        e = _fs(params, "link_loss")
        assert e["known"] is False and e["action"] is None
        assert e["text"].startswith("PX4 parameter not reported") and "NAV_DLL_ACT" in e["text"]
    # Five triggers, always, in this order
    assert [x["trigger"] for x in fleetmod.px4_failsafe_summary(None)] == \
        ["link_loss", "rc_loss", "low_battery", "geofence", "flight_time"]


def test_link_loss_timeline_includes_com_fail_act_t():
    e = _fs({**LIVE, "COM_DL_LOSS_T": 15, "COM_FAIL_ACT_T": 7.5}, "link_loss")
    assert "No GCS heartbeat for 15 s (COM_DL_LOSS_T) → Hold 7.5 s (COM_FAIL_ACT_T) → Return" in e["text"]
    # PX4 skips the hold when COM_FAIL_ACT_T <= 0.1 s (failsafe/framework.cpp)
    e0 = _fs({**LIVE, "COM_FAIL_ACT_T": 0.0}, "link_loss")
    assert e0["known"] is True and "COM_FAIL_ACT_T" not in e0["text"] and "→ Return (NAV_DLL_ACT=2)" in e0["text"]
    # Missing hold time: the sentence would be wrong, so it says so
    e_miss = _fs({k: v for k, v in LIVE.items() if k != "COM_FAIL_ACT_T"}, "link_loss")
    assert e_miss["known"] is False and e_miss["action"] == "Return" and "COM_FAIL_ACT_T" in e_miss["text"]


def test_rc_loss_depends_on_com_rc_in_mode():
    e4 = _fs({**LIVE, "COM_RC_IN_MODE": 4, "NAV_RCL_ACT": 3}, "rc_loss")
    assert (e4["known"], e4["action"], e4["text"]) == (True, "None", "No RC configured (COM_RC_IN_MODE=4)")
    e3 = _fs({**LIVE, "NAV_RCL_ACT": 3, "COM_RCL_EXCEPT": 5}, "rc_loss")
    assert e3["known"] is True and e3["action"] == "Land"
    assert e3["text"] == ("RC signal lost (COM_RC_IN_MODE=3) → Hold 5 s (COM_FAIL_ACT_T) → Land (NAV_RCL_ACT=3); "
                          "not in Mission, Offboard (COM_RCL_EXCEPT=5)")
    unknown = _fs({k: v for k, v in LIVE.items() if k != "COM_RC_IN_MODE"}, "rc_loss")
    assert unknown["known"] is False and unknown["action"] is None and "COM_RC_IN_MODE" in unknown["text"]
    assert unknown["params"]["COM_RC_IN_MODE"] is None and unknown["params"]["NAV_RCL_ACT"] == 2.0


def test_low_battery_geofence_and_flight_time_texts():
    bat = _fs(LIVE, "low_battery")
    assert bat["known"] is True and bat["action"] == "Return"
    assert bat["text"] == ("Return at critical, land at emergency (COM_LOW_BAT_ACT=3); PX4 low 15% / critical 7% / "
                           "emergency 5% (BAT_LOW_THR/BAT_CRIT_THR/BAT_EMERGEN_THR)")
    assert _fs({**LIVE, "COM_LOW_BAT_ACT": 0}, "low_battery")["text"].startswith("Warning only")
    assert _fs({**LIVE, "COM_LOW_BAT_ACT": 2}, "low_battery")["action"] == "Land"
    assert _fs({k: v for k, v in LIVE.items() if k != "BAT_CRIT_THR"}, "low_battery")["known"] is False

    gf = _fs(LIVE, "geofence")
    assert gf["action"] == "Return" and gf["text"].startswith("Fence breach → Hold 5 s (COM_FAIL_ACT_T) → Return (GF_ACTION=3)")
    assert "300 m from Home (GF_MAX_HOR_DIST)" in gf["text"] and "50 m above Home (GF_MAX_VER_DIST)" in gf["text"]
    assert _fs({**LIVE, "GF_ACTION": 4}, "geofence")["action"] == "Terminate"

    ft = _fs(LIVE, "flight_time")
    assert ft["action"] == "None" and ft["text"].startswith("No PX4 flight-time limit (COM_FLT_TIME_MAX=-1)")
    ft2 = _fs({**LIVE, "COM_FLT_TIME_MAX": 900}, "flight_time")
    assert ft2["action"] == "Return" and ft2["text"].startswith("Return after 15 min of flight (COM_FLT_TIME_MAX)")
    # PX4 v1.18 folds the old COM_FLTT_LOW_ACT into COM_LOW_BAT_ACT: 3 returns on low remaining time, 5 only warns
    assert "remaining flight time low → Return (COM_LOW_BAT_ACT=3)" in ft2["text"]
    assert ft2["params"] == {"COM_FLT_TIME_MAX": 900.0, "COM_LOW_BAT_ACT": 3.0}
    ft5 = _fs({**LIVE, "COM_FLT_TIME_MAX": 900, "COM_LOW_BAT_ACT": 5}, "flight_time")
    assert "remaining flight time low → Warning (COM_LOW_BAT_ACT=5)" in ft5["text"]
    ft_unknown = _fs({k: v for k, v in LIVE.items() if k != "COM_LOW_BAT_ACT"}, "flight_time")
    assert ft_unknown["known"] is False and ft_unknown["text"] == "PX4 parameter not reported: COM_LOW_BAT_ACT"


def test_px4_v1_18_failsafe_enums():
    bat5 = _fs({**LIVE, "COM_LOW_BAT_ACT": 5}, "low_battery")
    assert bat5["known"] is True and bat5["action"] == "Return"
    assert bat5["text"].startswith("Return at critical, land at emergency (COM_LOW_BAT_ACT=5)")
    # COM_RCL_EXCEPT bit 1 is "Auto modes" on v1.18 (was Hold); bits 3/4 are new
    e = _fs({**LIVE, "COM_RCL_EXCEPT": 2 | 8 | 16}, "rc_loss")
    assert e["text"].endswith("; not in Auto modes, External modes, Altitude Cruise (COM_RCL_EXCEPT=26)")
    hold = _fs({**LIVE, "NAV_RCL_ACT": 7}, "rc_loss")
    assert hold["known"] is True and hold["action"] == "Hold" and "no failsafe (NAV_RCL_ACT=7)" in hold["text"]
    dll = _fs({**LIVE, "COM_DLL_EXCEPT": 4}, "link_loss")
    assert dll["action"] == "Return" and dll["text"].endswith("; not while landing; not in Offboard (COM_DLL_EXCEPT=4)")


@pytest.fixture
def env(tmp_path):
    f = FakeFleet()
    f.plugins = FakePlugins()
    f.caps = {"drone1": {"px4_params": dict(LIVE), "px4_params_reason": ""},
              "drone2": {"px4_params": None, "px4_params_reason": "PX4 params stale"}}
    f.capabilities = lambda n: f.caps.get(n)
    a = appmod.create_app(fleet=f, tokens={"tr": "alice"}, log_path=tmp_path / "log.jsonl",
                          control_path=tmp_path / "control.json", jobs_path=tmp_path / "jobs.json",
                          plugins=FakePlugins.manifests, plugin_call=f.plugins, geofence_path=tmp_path / "fence.json")
    return f, TestClient(a)


def test_drone_view_has_landed_fields_thresholds_limits_and_failsafes(env):
    f, c = env
    f.states["drone1"].update(landed_state_valid=True, disarmed_in_air=True, last_disarm_reason="KILL_SWITCH")
    d1 = c.get("/api/v1/drones/drone1", headers=R).json()
    assert d1["landed_state_valid"] is True
    assert d1["disarmed_in_air"] is True and d1["last_disarm_reason"] == "KILL_SWITCH"
    assert d1["battery"]["thresholds"] == {"low": 0.15, "crit": 0.07, "emergency": 0.05}
    assert d1["limits"] == {"gf_max_hor_dist": 300.0, "gf_max_ver_dist": 50.0, "mpc_xy_cruise": 8.0}
    assert [x["trigger"] for x in d1["px4_failsafes"]] == ["link_loss", "rc_loss", "low_battery", "geofence", "flight_time"]
    assert all(x["known"] for x in d1["px4_failsafes"])

    # Params stale and an older drone_core without the new fields: keys present, values null / false
    d2 = c.get("/api/v1/drones/drone2", headers=R).json()
    assert d2["landed_state_valid"] is None and d2["disarmed_in_air"] is False and d2["last_disarm_reason"] is None
    assert d2["battery"]["thresholds"] == {"low": None, "crit": None, "emergency": None}
    assert d2["limits"] == {"gf_max_hor_dist": None, "gf_max_ver_dist": None, "mpc_xy_cruise": None}
    assert not any(x["known"] for x in d2["px4_failsafes"])
    f.states["drone2"]["last_disarm_reason"] = ""
    assert c.get("/api/v1/drones", headers=R).json()[1]["last_disarm_reason"] is None


def test_config_limits_from_live_caps(env):
    f, c = env
    cfg = c.get("/api/v1/config", headers=R).json()
    assert cfg["pinned"] == cfg["geofence"] == {"radius_m": None, "max_altitude_m": 50.0}
    assert cfg["live"]["drone1"] == {"gf_max_hor_dist": 300.0, "gf_max_ver_dist": 50.0, "mpc_xy_cruise": 8.0}
    assert cfg["live"]["drone2"] == {"gf_max_hor_dist": None, "gf_max_ver_dist": None, "mpc_xy_cruise": None}
    f.caps["drone1"]["px4_params"]["GF_MAX_HOR_DIST"] = 0.0     # PX4 limit disabled
    assert c.get("/api/v1/config", headers=R).json()["live"]["drone1"]["gf_max_hor_dist"] == 0.0


def test_commands_refused_against_live_px4_limits_never_clamped(env):
    f, c = env

    def cmd(drone, command, **args):
        return c.post(f"/api/v1/drones/{drone}/{command}", json=args, headers=R)

    r = cmd("drone1", "takeoff", altitude=60)
    assert r.status_code == 422 and "GF_MAX_VER_DIST=50 m" in r.json()["detail"]
    assert not any(x[1] == "takeoff_to" for x in f.calls)
    assert cmd("drone1", "takeoff", altitude=50).status_code == 200

    # DroneOS's own height bound applies with no PX4 limit, and says it's DroneOS's
    r = cmd("drone2", "goto", north=10, east=0, altitude=130)
    assert r.status_code == 422 and "DroneOS" in r.json()["detail"]
    f.caps["drone2"]["px4_params"] = {"GF_MAX_VER_DIST": 0.0, "GF_MAX_HOR_DIST": 0.0}   # PX4 limits disabled
    assert cmd("drone2", "goto", north=10, east=0, altitude=100).status_code == 200

    # Orbit: refused when its far side is beyond GF_MAX_HOR_DIST
    r = cmd("drone1", "orbit", north=250, east=0, radius=60, speed=3)
    assert r.status_code == 422 and "GF_MAX_HOR_DIST=300 m" in r.json()["detail"] and "310 m" in r.json()["detail"]
    assert cmd("drone1", "orbit", north=200, east=0, radius=60, speed=3).status_code == 200
    r = cmd("drone1", "goto", north=0, east=301)
    assert r.status_code == 422 and "GF_MAX_HOR_DIST" in r.json()["detail"]


def test_link_loss_window_from_stamped_params():
    assert flights.link_loss_window({})[0] == flights.LINK_LOSS_RETURN_MAX_S
    assert flights.link_loss_window({"COM_DL_LOSS_T": 10})[0] == flights.LINK_LOSS_RETURN_MAX_S
    limit, basis = flights.link_loss_window({"COM_DL_LOSS_T": 10, "COM_FAIL_ACT_T": 5.0})
    assert limit == 5.0 + flights.LINK_LOSS_REACTION_S and "COM_DL_LOSS_T" in basis and "COM_FAIL_ACT_T" in basis
    assert flights.link_loss_window({"COM_DL_LOSS_T": 10, "COM_FAIL_ACT_T": 0.0})[0] == flights.LINK_LOSS_REACTION_S

    def row(t, agl, nav, land="AIRBORNE", armed="ARMED", fs=None):
        return {"t": t, "agl": agl, "altitude": 250.0 + agl, "nav_state": nav, "local_x": 0.0, "local_y": 0.0,
                "landing_state": land, "arming_state": armed, "failsafe_reasons": fs or [], "gps_fix_type": "3D",
                "gps_satellites_used": 10, "position_valid": True, "global_position_valid": True}

    # Return 10 s after PX4 declared the link lost: within 15 s, but PX4 should have acted after its 5 s hold
    s = [row(0.0, 0.0, "AUTO_TAKEOFF", land="ON_GROUND"), row(8.0, 25.0, "PATROL"),
         row(10.0, 25.0, "AUTO_LOITER", fs=["gcs_connection_lost"]),
         row(20.0, 30.0, "AUTO_RTL", fs=["gcs_connection_lost"]),
         row(50.0, 0.0, "AUTO_RTL", land="LANDED", armed="DISARMED")]
    stamped = {"git_sha": "abc", "px4_params": {"COM_DL_LOSS_T": 10, "COM_FAIL_ACT_T": 5.0, "RTL_RETURN_ALT": 30.0}}
    f = next(x for x in flights.classify_bvlos_events(s, stamped) if x["code"] == "link_loss_failsafe")
    assert f["severity"] == "WARNING" and "> 7 s limit" in f["title"] and "COM_FAIL_ACT_T" in f["detail"]
    # Without the stamped params the documented 15 s fallback applies
    f_old = next(x for x in flights.classify_bvlos_events(s, {"px4_params": {}}) if x["code"] == "link_loss_failsafe")
    assert f_old["severity"] == "INFO"


def test_landed_and_airborne_use_drone_core_landing_states():
    assert flights._AIRBORNE == ("AIRBORNE",)
    assert flights._landed({"landing_state": "LANDED", "arming_state": "ARMED"})       # touched down, before auto-disarm
    assert flights._landed({"landing_state": "ON_GROUND", "arming_state": "ARMED"})
    assert not flights._landed({"landing_state": "UNKNOWN", "arming_state": "ARMED"})
    assert not flights._landed({"landing_state": "AIRBORNE", "arming_state": "ARMED"})
    assert flights._landed({"landing_state": "UNKNOWN", "arming_state": "DISARMED"})
