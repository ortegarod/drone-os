/**
 * @file safety_helpers.hpp
 * @brief Pure, deterministic helpers for companion telemetry validation/expiry,
 *        capabilities truthfulness, traffic avoidance escalation, and stale GPS clearing.
 */

#pragma once

#include <drone_interfaces/msg/traffic_avoidance.hpp>
#include <drone_interfaces/msg/traffic_conflict.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>

namespace drone_core {
namespace safety {

constexpr double kCompanionMaxAgeS = 15.0;  // 3 publish periods (probe publishes every 5 s)
constexpr std::chrono::seconds kCompanionMaxAge{15};
constexpr std::chrono::seconds kRejectLogThrottle{10};

inline std::string json_escape(const std::string& in) {
    std::string out;
    out.reserve(in.size());
    for (char c : in) {
        if (c == '"' || c == '\\') {
            out += '\\';
            out += c;
        } else if (static_cast<unsigned char>(c) < 0x20) {
            out += ' ';
        } else {
            out += c;
        }
    }
    return out;
}

inline std::string trim_ws(std::string s) {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t' || s.front() == '\r' || s.front() == '\n')) {
        s.erase(s.begin());
    }
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r' || s.back() == '\n')) {
        s.pop_back();
    }
    return s;
}

inline std::string ascii_lower(std::string s) {
    for (char& c : s) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return s;
}

inline bool is_nonfinite_token(const std::string& raw) {
    const std::string s = ascii_lower(trim_ws(raw));
    if (s == "nan" || s == ".nan" || s == "+nan" || s == "-nan" || s == "+.nan" || s == "-.nan" ||
        s == "inf" || s == ".inf" || s == "+inf" || s == "-inf" || s == "+.inf" || s == "-.inf" ||
        s == "infinity" || s == "+infinity" || s == "-infinity") {
        return true;
    }
    if (s.empty()) {
        return false;
    }
    char* endp = nullptr;
    errno = 0;
    const double dv = std::strtod(s.c_str(), &endp);
    if (endp == s.c_str() + s.size()) {
        return errno == ERANGE || !std::isfinite(dv);
    }
    return false;
}

inline bool parse_finite_double_str(const std::string& raw, double& out) {
    const std::string s = trim_ws(raw);
    if (s.empty() || is_nonfinite_token(s)) {
        return false;
    }
    if (s.size() >= 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        return false;
    }
    if (s.size() >= 3 && (s[0] == '+' || s[0] == '-') && s[1] == '0' && (s[2] == 'x' || s[2] == 'X')) {
        return false;
    }
    char* endp = nullptr;
    errno = 0;
    const double dv = std::strtod(s.c_str(), &endp);
    if (endp != s.c_str() + s.size() || errno == ERANGE || !std::isfinite(dv)) {
        return false;
    }
    out = dv;
    return true;
}

inline bool parse_finite_double_node(const YAML::Node& node, double& out) {
    if (!node || !node.IsScalar() || node.IsNull() || node.Tag() == "!") {
        return false;
    }
    return parse_finite_double_str(node.Scalar(), out);
}

inline bool parse_finite_int_node(const YAML::Node& node, int& out) {
    double dv = 0.0;
    if (!parse_finite_double_node(node, dv)) {
        return false;
    }
    if (std::floor(dv) != dv || dv < static_cast<double>(INT_MIN) || dv > static_cast<double>(INT_MAX)) {
        return false;
    }
    out = static_cast<int>(dv);
    return true;
}

inline bool parse_bool_node(const YAML::Node& node, bool& out) {
    if (!node || !node.IsScalar() || node.IsNull() || node.Tag() == "!") {
        return false;
    }
    const std::string s = ascii_lower(trim_ws(node.Scalar()));
    if (s == "true") {
        out = true;
        return true;
    }
    if (s == "false") {
        out = false;
        return true;
    }
    return false;
}

inline bool is_yaml_null(const YAML::Node& node) {
    if (!node || node.IsNull()) {
        return true;
    }
    if (node.IsScalar() && node.Tag() != "!") {
        const std::string s = trim_ws(node.Scalar());
        return s == "null" || s == "~";
    }
    return false;
}

inline bool is_json_number(const std::string& s) {
    if (s.empty()) {
        return false;
    }
    size_t i = 0;
    if (s[i] == '-') {
        ++i;
        if (i == s.size()) {
            return false;
        }
    }
    if (s[i] == '0') {
        ++i;
    } else if (s[i] >= '1' && s[i] <= '9') {
        ++i;
        while (i < s.size() && s[i] >= '0' && s[i] <= '9') {
            ++i;
        }
    } else {
        return false;
    }
    if (i < s.size() && s[i] == '.') {
        ++i;
        if (i == s.size() || s[i] < '0' || s[i] > '9') {
            return false;
        }
        while (i < s.size() && s[i] >= '0' && s[i] <= '9') {
            ++i;
        }
    }
    if (i < s.size() && (s[i] == 'e' || s[i] == 'E')) {
        ++i;
        if (i < s.size() && (s[i] == '+' || s[i] == '-')) {
            ++i;
        }
        if (i == s.size() || s[i] < '0' || s[i] > '9') {
            return false;
        }
        while (i < s.size() && s[i] >= '0' && s[i] <= '9') {
            ++i;
        }
    }
    return i == s.size();
}

inline std::string serialize_params_map(const YAML::Node& map_node, int* out_com_arm_odid = nullptr) {
    if (!map_node || !map_node.IsMap()) {
        return "";
    }
    std::string out = "{";
    bool first = true;
    for (auto it = map_node.begin(); it != map_node.end(); ++it) {
        if (!it->first.IsScalar() || !it->second.IsScalar() || is_yaml_null(it->second)) {
            continue;
        }
        const std::string key = it->first.Scalar();
        const std::string val = trim_ws(it->second.Scalar());
        const bool explicit_str = (it->second.Tag() == "!");
        if (key.empty() || val.empty() || (!explicit_str && is_nonfinite_token(val))) {
            continue;
        }
        double dv = 0.0;
        const bool is_num = !explicit_str && is_json_number(val) && parse_finite_double_str(val, dv);
        if (key == "COM_ARM_ODID" && out_com_arm_odid && is_num && std::floor(dv) == dv &&
            dv >= static_cast<double>(INT_MIN) && dv <= static_cast<double>(INT_MAX)) {
            *out_com_arm_odid = static_cast<int>(dv);
        }
        if (!first) {
            out += ",";
        }
        first = false;
        out += "\"" + json_escape(key) + "\":";
        if (is_num) {
            char num_buf[64];
            if (std::floor(dv) == dv && std::fabs(dv) < 1e15 && val.find('.') == std::string::npos &&
                val.find('e') == std::string::npos && val.find('E') == std::string::npos) {
                std::snprintf(num_buf, sizeof(num_buf), "%.0f", dv);
                out += num_buf;
            } else {
                out += val;
            }
        } else if (!explicit_str && (val == "true" || val == "false")) {
            out += val;
        } else {
            out += "\"" + json_escape(val) + "\"";
        }
    }
    out += "}";
    return first ? "" : out;
}

inline bool parse_params_json(const std::string& raw_in, std::string& out_json, int* out_com_arm_odid = nullptr,
                              std::string* out_err = nullptr) {
    const std::string raw = trim_ws(raw_in);
    if (raw.size() < 2 || raw.front() != '{' || raw.back() != '}') {
        if (out_err) *out_err = "px4_params payload is not a JSON object";
        return false;
    }
    YAML::Node doc;
    try {
        doc = YAML::Load(raw);
    } catch (const std::exception& e) {
        if (out_err) *out_err = std::string("px4_params parse error: ") + e.what();
        return false;
    }
    if (!doc || !doc.IsMap()) {
        if (out_err) *out_err = "px4_params root is not a map";
        return false;
    }
    out_json = serialize_params_map(doc, out_com_arm_odid);
    return true;
}

// Numeric entries of a flat px4_params JSON object ({"NAME": number, ...}); other entries are skipped.
inline bool parse_params_map(const std::string& raw_in, std::map<std::string, double>& out,
                             std::string* out_err = nullptr) {
    out.clear();
    std::string json;
    if (!parse_params_json(raw_in, json, nullptr, out_err)) {
        return false;
    }
    const YAML::Node doc = YAML::Load(raw_in);
    for (auto it = doc.begin(); it != doc.end(); ++it) {
        if (!it->first.IsScalar() || !it->second.IsScalar() || is_yaml_null(it->second) || it->second.Tag() == "!") {
            continue;
        }
        const std::string val = trim_ws(it->second.Scalar());
        double dv = 0.0;
        if (is_json_number(val) && parse_finite_double_str(val, dv)) {
            out[it->first.Scalar()] = dv;
        }
    }
    return true;
}

inline bool is_time_point_fresh(std::chrono::steady_clock::time_point tp,
                                std::chrono::steady_clock::time_point now_steady) {
    if (tp == std::chrono::steady_clock::time_point{}) {
        return false;
    }
    return std::chrono::duration<double>(now_steady - tp).count() <= kCompanionMaxAgeS;
}

inline long long age_seconds(std::chrono::steady_clock::time_point tp,
                             std::chrono::steady_clock::time_point now_steady) {
    if (tp == std::chrono::steady_clock::time_point{}) {
        return -1;
    }
    return std::max(0LL, static_cast<long long>(
                             std::floor(std::chrono::duration<double>(now_steady - tp).count())));
}

struct CompanionData {
    bool has_data = false;
    std::chrono::steady_clock::time_point rx_steady{};
    std::chrono::steady_clock::time_point logger_rx_steady{};
    std::chrono::steady_clock::time_point params_rx_steady{};
    std::chrono::steady_clock::time_point odid_rx_steady{};
    std::string px4_firmware_version;
    std::string px4_git_sha;
    bool px4_link_ok = true;
    bool has_logger_status = false;
    bool onboard_logger_ok = false;
    double onboard_disk_free_mb = -1.0;
    bool has_sdlog_mode = false;
    int px4_sdlog_mode = 0;
    bool has_sdlog_backend = false;
    int px4_sdlog_backend = 0;   // SDLOG_BACKEND bitmask; bit 0 = SD card (PX4 v1.18 logger/module.yaml)
    int com_arm_odid = 0;
    bool odid_mav_fresh = false;
    bool odid_mav_status_ok = true;
    std::string odid_mav_error;
    std::string px4_params_json;
};

inline bool is_companion_fresh(const CompanionData& cs, std::chrono::steady_clock::time_point now_steady) {
    return cs.has_data && is_time_point_fresh(cs.rx_steady, now_steady);
}

inline bool is_file_mtime_stale(double mtime_s, double wall_now_s) {
    return !std::isfinite(mtime_s) || !std::isfinite(wall_now_s) || (wall_now_s - mtime_s) > kCompanionMaxAgeS;
}

enum class CompanionParseStatus {
    ACCEPTED,
    IGNORED_STALE_FILE,
    REJECTED,
};

inline CompanionParseStatus parse_companion_json(
    const std::string& raw_in,
    const CompanionData& prev,
    bool from_file,
    double wall_now_s,
    std::chrono::steady_clock::time_point rx_steady,
    CompanionData& out,
    std::string& reject_reason) {
    reject_reason.clear();
    const std::string raw = trim_ws(raw_in);
    if (raw.size() < 2 || raw.front() != '{' || raw.back() != '}') {
        reject_reason = "not a JSON object";
        return CompanionParseStatus::REJECTED;
    }
    YAML::Node doc;
    try {
        doc = YAML::Load(raw);
    } catch (const std::exception& e) {
        reject_reason = std::string("JSON parse failed: ") + e.what();
        return CompanionParseStatus::REJECTED;
    }
    if (!doc || !doc.IsMap()) {
        reject_reason = "root is not a map";
        return CompanionParseStatus::REJECTED;
    }

    // Validate all numeric and boolean fields used by drone_core before mutating state.
    bool has_stamp = false;
    double stamp_s = 0.0;
    if (doc["stamp"] && !is_yaml_null(doc["stamp"])) {
        if (!parse_finite_double_node(doc["stamp"], stamp_s)) {
            reject_reason = "non-finite or invalid numeric field 'stamp'";
            return CompanionParseStatus::REJECTED;
        }
        has_stamp = true;
    }
    if (from_file && has_stamp && (wall_now_s - stamp_s) > kCompanionMaxAgeS) {
        return CompanionParseStatus::IGNORED_STALE_FILE;
    }

    bool has_disk = false;
    double disk_mb = -1.0;
    if (doc["onboard_disk_free_mb"] && !is_yaml_null(doc["onboard_disk_free_mb"])) {
        if (!parse_finite_double_node(doc["onboard_disk_free_mb"], disk_mb)) {
            reject_reason = "non-finite or invalid numeric field 'onboard_disk_free_mb'";
            return CompanionParseStatus::REJECTED;
        }
        has_disk = true;
    }

    bool has_com_arm_odid = false;
    int com_arm_odid = 0;
    if (doc["com_arm_odid"] && !is_yaml_null(doc["com_arm_odid"])) {
        if (!parse_finite_int_node(doc["com_arm_odid"], com_arm_odid)) {
            reject_reason = "non-finite or invalid numeric field 'com_arm_odid'";
            return CompanionParseStatus::REJECTED;
        }
        has_com_arm_odid = true;
    }

    bool has_sdlog = false;
    int sdlog_mode = 0;
    if (doc["px4_sdlog_mode"] && !is_yaml_null(doc["px4_sdlog_mode"])) {
        if (!parse_finite_int_node(doc["px4_sdlog_mode"], sdlog_mode)) {
            reject_reason = "non-finite or invalid numeric field 'px4_sdlog_mode'";
            return CompanionParseStatus::REJECTED;
        }
        has_sdlog = true;
    }
    bool has_backend = false;
    int sdlog_backend = 0;
    if (doc["px4_sdlog_backend"] && !is_yaml_null(doc["px4_sdlog_backend"])) {
        if (!parse_finite_int_node(doc["px4_sdlog_backend"], sdlog_backend)) {
            reject_reason = "non-finite or invalid numeric field 'px4_sdlog_backend'";
            return CompanionParseStatus::REJECTED;
        }
        has_backend = true;
    }

    if (doc["px4_link_age_s"] && !is_yaml_null(doc["px4_link_age_s"])) {
        double link_age = 0.0;
        if (!parse_finite_double_node(doc["px4_link_age_s"], link_age)) {
            reject_reason = "non-finite or invalid numeric field 'px4_link_age_s'";
            return CompanionParseStatus::REJECTED;
        }
    }

    bool has_link_ok = false;
    bool link_ok = true;
    if (doc["px4_link_ok"] && !is_yaml_null(doc["px4_link_ok"])) {
        if (!parse_bool_node(doc["px4_link_ok"], link_ok)) {
            reject_reason = "invalid boolean field 'px4_link_ok'";
            return CompanionParseStatus::REJECTED;
        }
        has_link_ok = true;
    }

    bool has_logger = false;
    bool logger_ok = false;
    if (doc["onboard_logger_ok"] && !is_yaml_null(doc["onboard_logger_ok"])) {
        if (!parse_bool_node(doc["onboard_logger_ok"], logger_ok)) {
            reject_reason = "invalid boolean field 'onboard_logger_ok'";
            return CompanionParseStatus::REJECTED;
        }
        has_logger = true;
    }

    bool has_odid_fresh = false;
    bool odid_fresh = false;
    if (doc["odid_mav_fresh"] && !is_yaml_null(doc["odid_mav_fresh"])) {
        if (!parse_bool_node(doc["odid_mav_fresh"], odid_fresh)) {
            reject_reason = "invalid boolean field 'odid_mav_fresh'";
            return CompanionParseStatus::REJECTED;
        }
        has_odid_fresh = true;
    }

    bool has_odid_status = false;
    bool odid_status = true;
    if (doc["odid_mav_status_ok"] && !is_yaml_null(doc["odid_mav_status_ok"])) {
        if (!parse_bool_node(doc["odid_mav_status_ok"], odid_status)) {
            reject_reason = "invalid boolean field 'odid_mav_status_ok'";
            return CompanionParseStatus::REJECTED;
        }
        has_odid_status = true;
    }

    // Never carry forward expired state into a new update; each subsystem keeps its own receive timestamp
    // so partial updates cannot extend the lifetime of omitted fields past 15 s.
    CompanionData next = is_companion_fresh(prev, rx_steady) ? prev : CompanionData{};
    if (!is_time_point_fresh(next.logger_rx_steady, rx_steady)) {
        next.onboard_logger_ok = false;
    }
    if (!is_time_point_fresh(next.params_rx_steady, rx_steady)) {
        next.px4_params_json.clear();
        next.com_arm_odid = 0;
    }
    if (!is_time_point_fresh(next.odid_rx_steady, rx_steady)) {
        next.odid_mav_fresh = false;
    }

    next.has_data = true;
    next.rx_steady = rx_steady;
    next.px4_link_ok = has_link_ok ? link_ok : true;

    if (doc["px4_firmware_version"]) {
        if (is_yaml_null(doc["px4_firmware_version"])) {
            next.px4_firmware_version.clear();
        } else if (doc["px4_firmware_version"].IsScalar()) {
            next.px4_firmware_version = doc["px4_firmware_version"].Scalar();
        }
    }
    if (doc["px4_git_sha"]) {
        if (is_yaml_null(doc["px4_git_sha"])) {
            next.px4_git_sha.clear();
        } else if (doc["px4_git_sha"].IsScalar()) {
            next.px4_git_sha = doc["px4_git_sha"].Scalar();
        }
    }
    if (has_logger) {
        next.onboard_logger_ok = logger_ok;
        next.has_logger_status = true;
        next.logger_rx_steady = rx_steady;
    } else if (doc["onboard_logger_ok"] && is_yaml_null(doc["onboard_logger_ok"])) {
        next.onboard_logger_ok = false;
        next.has_logger_status = false;
        next.logger_rx_steady = {};
    }
    if (has_disk) {
        next.onboard_disk_free_mb = (disk_mb >= 0.0) ? disk_mb : -1.0;
    } else if (doc["onboard_disk_free_mb"] && is_yaml_null(doc["onboard_disk_free_mb"])) {
        next.onboard_disk_free_mb = -1.0;
    }
    if (has_sdlog) {
        next.px4_sdlog_mode = sdlog_mode;
        next.has_sdlog_mode = true;
    } else if (doc["px4_sdlog_mode"] && is_yaml_null(doc["px4_sdlog_mode"])) {
        next.has_sdlog_mode = false;
    }
    if (has_backend) {
        next.px4_sdlog_backend = sdlog_backend;
        next.has_sdlog_backend = true;
    } else if (doc["px4_sdlog_backend"] && is_yaml_null(doc["px4_sdlog_backend"])) {
        next.has_sdlog_backend = false;
    }
    if (has_com_arm_odid) {
        next.com_arm_odid = com_arm_odid;
    }
    if (has_odid_fresh) {
        next.odid_mav_fresh = odid_fresh;
        next.odid_rx_steady = odid_fresh ? rx_steady : std::chrono::steady_clock::time_point{};
    }
    if (has_odid_status) {
        next.odid_mav_status_ok = odid_status;
    }
    if (doc["odid_mav_error"]) {
        if (is_yaml_null(doc["odid_mav_error"])) {
            next.odid_mav_error.clear();
        } else if (doc["odid_mav_error"].IsScalar()) {
            next.odid_mav_error = doc["odid_mav_error"].Scalar();
        }
    }

    if (doc["px4_params"]) {
        if (is_yaml_null(doc["px4_params"])) {
            next.px4_params_json.clear();
            next.params_rx_steady = {};
        } else if (doc["px4_params"].IsMap()) {
            int odid_param = next.com_arm_odid;
            const std::string pjson = serialize_params_map(doc["px4_params"], &odid_param);
            next.px4_params_json = pjson;
            if (!pjson.empty()) {
                next.com_arm_odid = odid_param;
                next.params_rx_steady = rx_steady;
            } else {
                next.params_rx_steady = {};
            }
        } else {
            reject_reason = "field 'px4_params' is not a map";
            return CompanionParseStatus::REJECTED;
        }
    } else if (doc["px4_params_json"] && !is_yaml_null(doc["px4_params_json"])) {
        if (!doc["px4_params_json"].IsScalar()) {
            reject_reason = "field 'px4_params_json' is not a string";
            return CompanionParseStatus::REJECTED;
        }
        std::string pjson;
        int odid_param = next.com_arm_odid;
        std::string perr;
        if (!parse_params_json(doc["px4_params_json"].Scalar(), pjson, &odid_param, &perr)) {
            reject_reason = perr;
            return CompanionParseStatus::REJECTED;
        }
        next.px4_params_json = pjson;
        if (!pjson.empty()) {
            next.com_arm_odid = odid_param;
            next.params_rx_steady = rx_steady;
        } else {
            next.params_rx_steady = {};
        }
    }

    // When px4_link_ok is false, treat odid_mav_fresh as false and px4_params as null for that update.
    if (!next.px4_link_ok) {
        next.odid_mav_fresh = false;
        next.odid_rx_steady = {};
        next.px4_params_json.clear();
        next.params_rx_steady = {};
        next.com_arm_odid = 0;
        next.px4_firmware_version.clear();
        next.px4_git_sha.clear();
    }

    out = std::move(next);
    return CompanionParseStatus::ACCEPTED;
}

struct CompanionVerdict {
    bool has_companion_data = false;
    bool fresh = false;
    bool stale = false;
    long long age_s = -1;
    bool px4_link_ok = false;
    std::string px4_firmware_version;
    std::string px4_git_sha;
    bool onboard_logger_ok = false;
    std::string onboard_logger_reason;
    bool odid_mav_fresh = false;
    std::string odid_fallback_reason;
    int com_arm_odid = 0;
    std::string px4_params_json;
    std::string px4_params_reason;
};

inline CompanionVerdict evaluate_companion(
    const CompanionData& cs,
    std::chrono::steady_clock::time_point now_steady) {
    CompanionVerdict v;
    v.has_companion_data = cs.has_data;
    if (cs.has_data && cs.rx_steady != std::chrono::steady_clock::time_point{}) {
        v.age_s = age_seconds(cs.rx_steady, now_steady);
        v.fresh = is_time_point_fresh(cs.rx_steady, now_steady);
        v.stale = !v.fresh;
    }

    v.px4_link_ok = v.fresh && cs.px4_link_ok;
    if (v.px4_link_ok) {
        v.px4_firmware_version = cs.px4_firmware_version;
        v.px4_git_sha = cs.px4_git_sha;
    }

    // Logger verdict: true only with fresh companion logger status.
    const bool logger_fresh = cs.has_logger_status && v.fresh && is_time_point_fresh(cs.logger_rx_steady, now_steady);
    if (!cs.has_logger_status) {
        v.onboard_logger_ok = false;
        v.onboard_logger_reason = "no onboard logger status";
    } else if (!logger_fresh) {
        const long long l_age = (cs.logger_rx_steady != std::chrono::steady_clock::time_point{})
                                    ? age_seconds(cs.logger_rx_steady, now_steady)
                                    : v.age_s;
        v.onboard_logger_ok = false;
        v.onboard_logger_reason = "onboard logger status stale (" + std::to_string(l_age) + " s)";
    } else if (!cs.onboard_logger_ok) {
        v.onboard_logger_ok = false;
        // PX4 v1.18 disables the logger with SDLOG_BACKEND = 0 (no SD card bit); SDLOG_MODE -1 is migrated to it
        // (logger/module.yaml, param_translation.cpp:154-165)
        if (cs.has_sdlog_backend && (cs.px4_sdlog_backend & 1) == 0) {
            v.onboard_logger_reason = "PX4 onboard logger disabled (SDLOG_BACKEND without the SD card bit)";
        } else {
            v.onboard_logger_reason = "onboard logger reported not ready";
        }
    } else {
        v.onboard_logger_ok = true;
        v.onboard_logger_reason.clear();
    }

    // Remote ID MAVLink freshness and fallback reason.
    v.odid_mav_fresh = v.fresh && cs.px4_link_ok && cs.odid_mav_fresh &&
                       is_time_point_fresh(cs.odid_rx_steady, now_steady);
    if (v.stale) {
        v.odid_fallback_reason = "companion status stale (" + std::to_string(v.age_s) + " s)";
    } else if (cs.has_data && !cs.px4_link_ok) {
        v.odid_fallback_reason = "PX4 companion link not healthy (px4_link_ok=false)";
    } else if (v.fresh && !cs.odid_mav_error.empty()) {
        v.odid_fallback_reason = cs.odid_mav_error;
    } else {
        v.odid_fallback_reason = "Open Drone ID status unavailable";
    }

    // px4_params and com_arm_odid freshness.
    const bool params_fresh = v.fresh && cs.px4_link_ok && !cs.px4_params_json.empty() &&
                              is_time_point_fresh(cs.params_rx_steady, now_steady);
    if (v.stale) {
        v.px4_params_json.clear();
        v.px4_params_reason = "px4_params stale (" + std::to_string(v.age_s) + " s)";
        v.com_arm_odid = 0;
    } else if (cs.has_data && !cs.px4_link_ok) {
        v.px4_params_json.clear();
        v.px4_params_reason = "PX4 companion link not healthy (px4_link_ok=false)";
        v.com_arm_odid = 0;
    } else if (params_fresh) {
        v.px4_params_json = cs.px4_params_json;
        v.px4_params_reason.clear();
        v.com_arm_odid = cs.com_arm_odid;
    } else if (cs.params_rx_steady != std::chrono::steady_clock::time_point{} &&
               !is_time_point_fresh(cs.params_rx_steady, now_steady)) {
        const long long p_age = age_seconds(cs.params_rx_steady, now_steady);
        v.px4_params_json.clear();
        v.px4_params_reason = "px4_params stale (" + std::to_string(p_age) + " s)";
        v.com_arm_odid = 0;
    } else {
        v.px4_params_json.clear();
        v.px4_params_reason = "no px4_params received";
        v.com_arm_odid = (v.fresh && cs.px4_link_ok) ? cs.com_arm_odid : 0;
    }

    return v;
}

struct RemoteIdVerdict {
    bool status_ok = false;
    bool system_present = false;
    bool system_healthy = false;
    bool odid_mav_fresh = false;
    int com_arm_odid = 0;
    std::string error;
};

inline RemoteIdVerdict evaluate_remote_id(
    bool vehicle_status_valid,
    bool vehicle_odid_present,
    bool vehicle_odid_healthy,
    const CompanionVerdict& cv,
    bool odid_mav_status_ok,
    const std::string& odid_mav_error) {
    RemoteIdVerdict r;
    r.odid_mav_fresh = cv.odid_mav_fresh;
    r.com_arm_odid = cv.com_arm_odid;

    // Never report Remote ID healthy when accepted companion data has expired or reports a dead PX4 link:
    // otherwise a probe crash after an ODID pre-arm failure would silently clear the failure.
    if (cv.stale || (cv.has_companion_data && !cv.px4_link_ok)) {
        r.system_present = vehicle_status_valid ? vehicle_odid_present : false;
        r.system_healthy = vehicle_status_valid ? vehicle_odid_healthy : false;
        r.status_ok = false;
        r.error = cv.odid_fallback_reason;
        return r;
    }

    if (vehicle_status_valid) {
        r.system_present = vehicle_odid_present;
        r.system_healthy = vehicle_odid_healthy;
        if (!r.system_present) {
            r.status_ok = false;
            r.error = (cv.odid_mav_fresh && !odid_mav_error.empty()) ? odid_mav_error : "Open Drone ID system missing";
        } else if (!r.system_healthy) {
            r.status_ok = false;
            r.error = (cv.odid_mav_fresh && !odid_mav_error.empty()) ? odid_mav_error : "Open Drone ID system not ready";
        } else if (cv.odid_mav_fresh && !odid_mav_status_ok) {
            r.status_ok = false;
            r.error = odid_mav_error.empty() ? "Open Drone ID pre-arm check failed" : odid_mav_error;
        } else {
            r.status_ok = true;
            r.error.clear();
        }
    } else if (cv.odid_mav_fresh) {
        r.system_present = true;
        r.system_healthy = odid_mav_status_ok;
        r.status_ok = odid_mav_status_ok;
        r.error = r.status_ok ? "" : (odid_mav_error.empty() ? "Open Drone ID system not ready" : odid_mav_error);
    } else {
        r.system_present = false;
        r.system_healthy = false;
        r.status_ok = false;
        r.error = cv.odid_fallback_reason;
    }
    return r;
}

// --- Traffic avoidance pure decision and escalation helpers ---

constexpr float kFloorDescentHysteresisM = 2.0f;
constexpr float kDatumMarginPressureM = 15.0f;
constexpr float kDatumMarginHaeM = 30.0f;

inline float datum_vertical_margin_m(uint8_t alt_datum) {
    using TC = drone_interfaces::msg::TrafficConflict;
    switch (alt_datum) {
        case TC::DATUM_PRESSURE:
            return kDatumMarginPressureM;
        case TC::DATUM_HAE:
            return kDatumMarginHaeM;
        default:
            return 0.0f;
    }
}

inline bool is_manual_pilot_mode(uint8_t raw_nav) {
    using VS = px4_msgs::msg::VehicleStatus;
    switch (raw_nav) {
        case VS::NAVIGATION_STATE_MANUAL:
        case VS::NAVIGATION_STATE_ALTCTL:
        case VS::NAVIGATION_STATE_POSCTL:
        case VS::NAVIGATION_STATE_POSITION_SLOW:
        case VS::NAVIGATION_STATE_ACRO:
        case VS::NAVIGATION_STATE_STAB:
            return true;
        default:
            return false;
    }
}

inline bool is_landing_or_terminal_mode(uint8_t raw_nav) {
    using VS = px4_msgs::msg::VehicleStatus;
    switch (raw_nav) {
        case VS::NAVIGATION_STATE_AUTO_LAND:
        case VS::NAVIGATION_STATE_AUTO_PRECLAND:
        case VS::NAVIGATION_STATE_DESCEND:
        case VS::NAVIGATION_STATE_TERMINATION:
            return true;
        default:
            return false;
    }
}

inline bool is_takeoff_mode(uint8_t raw_nav) {
    using VS = px4_msgs::msg::VehicleStatus;
    return raw_nav == VS::NAVIGATION_STATE_AUTO_TAKEOFF ||
           raw_nav == VS::NAVIGATION_STATE_AUTO_VTOL_TAKEOFF;
}

inline const char* traffic_action_name(uint8_t action) {
    using TA = drone_interfaces::msg::TrafficAvoidance;
    switch (action) {
        case TA::ACTION_HOLD:
            return "HOLD";
        case TA::ACTION_DESCEND_HOLD:
            return "DESCEND_HOLD";
        case TA::ACTION_LAND:
            return "LAND";
        case TA::ACTION_RTL:
            return "RTL";
        default:
            return "NONE";
    }
}

inline std::string format_icao_hex(uint32_t icao_address) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%06x", static_cast<unsigned int>(icao_address & 0xFFFFFFu));
    return buf;
}

inline uint8_t next_traffic_escalation_action(uint8_t failed_action) {
    using TA = drone_interfaces::msg::TrafficAvoidance;
    switch (failed_action) {
        case TA::ACTION_DESCEND_HOLD:
            return TA::ACTION_HOLD;
        case TA::ACTION_HOLD:
        case TA::ACTION_RTL:
            return TA::ACTION_LAND;
        default:
            return TA::ACTION_NONE;
    }
}

inline bool parse_geofence_floor_json(const std::string& raw_in, bool& floor_known, float& floor_m,
                                      std::string* out_err = nullptr) {
    floor_known = false;
    floor_m = NAN;
    const std::string raw = trim_ws(raw_in);
    if (raw.size() < 2 || raw.front() != '{' || raw.back() != '}') {
        if (out_err) *out_err = "geofence_status payload is not a JSON object";
        return false;
    }
    YAML::Node doc;
    try {
        doc = YAML::Load(raw);
    } catch (const std::exception& e) {
        if (out_err) *out_err = std::string("geofence_status parse error: ") + e.what();
        return false;
    }
    if (!doc || !doc.IsMap()) {
        if (out_err) *out_err = "geofence_status root is not a map";
        return false;
    }
    const YAML::Node node = doc["min_cruise_altitude_m"];
    if (!node || is_yaml_null(node)) {
        return true;
    }
    double dv = 0.0;
    if (!parse_finite_double_node(node, dv) || dv < 0.0 || dv > 10000.0) {
        if (out_err) *out_err = "invalid min_cruise_altitude_m in geofence_status";
        return false;
    }
    if (dv > 0.0) {
        floor_known = true;
        floor_m = static_cast<float>(dv);
    }
    return true;
}

struct TrafficDecisionInput {
    bool armed = false;
    bool airborne = false;                  // landing_state == LandingState::AIRBORNE
    std::string landed_state_unknown;       // why the landed state is UNKNOWN (PX4 data stale...), "" when known
    uint8_t raw_nav_state = 255;
    bool px4_failsafe = false;
    std::vector<std::string> failsafe_reasons;

    // Active warning conflict (has_warning == true)
    bool has_warning = false;
    uint8_t alt_datum = drone_interfaces::msg::TrafficConflict::DATUM_UNKNOWN;
    float rel_alt_m = NAN;                  // aircraft minus drone in alt_datum; NaN if DATUM_UNKNOWN
    float vertical_rate_mps = 0.0f;         // relative vertical rate (aircraft minus drone, up positive)
    float time_to_loss_of_wc_s = 0.0f;      // predicted entry into well clear (0 if already inside)

    // Ownship Home and site cruise floor
    bool home_valid = false;
    float home_alt_amsl = NAN;
    float height_above_home = NAN;
    bool floor_known = false;               // min_cruise_altitude_m > 0
    float floor_m = NAN;

    // Surveillance loss (evaluated when !has_warning)
    bool surveillance_lost = false;
    std::string surveillance_problem;
    double surveillance_lost_s = 0.0;
    double lost_grace_s = 10.0;
    bool bvlos_mode = false;
};

struct TrafficDecision {
    uint8_t action = drone_interfaces::msg::TrafficAvoidance::ACTION_NONE;
    uint8_t phase = drone_interfaces::msg::TrafficAvoidance::PHASE_ALERT_ONLY;
    float target_alt_amsl_m = NAN;
    std::string reason;
    bool valid = false;
};

// An onboard node (drone_patrol 5 Hz, drone_landing 2 Hz) silent for longer than this has died or hung, and its PX4
// registrations went with it: PX4 drops a plain check or flags a mode unresponsive after 3 missed 300 ms requests.
constexpr double ONBOARD_NODE_STALE_S = 2.0;

// "" while the node reports, else what the pilot lost. age_s: since its last status (since drone_core started when
// it never reported).
inline std::string onboard_node_problem(const std::string& node, const std::string& lost, double age_s) {
    if (!(age_s > ONBOARD_NODE_STALE_S)) {
        return "";
    }
    char buf[64];
    std::snprintf(buf, sizeof(buf), " not reporting for %.1f s: ", age_s);
    return node + buf + lost;
}

// The onboard nodes that died in flight, as {node, problem}. Only while armed: on the ground the pre-flight check
// reports them, and nothing is lost that a flight depends on yet.
inline std::vector<std::pair<std::string, std::string>> onboard_nodes_lost(bool armed, double patrol_age_s,
                                                                           double landing_age_s) {
    std::vector<std::pair<std::string, std::string>> out;
    if (!armed) {
        return out;
    }
    std::string p = onboard_node_problem("drone_patrol", "onboard DAA arming check and PATROL gone", patrol_age_s);
    if (!p.empty()) {
        out.emplace_back("drone_patrol", p);
    }
    p = onboard_node_problem("drone_landing", "landing-spot check (LZ_CHECK) gone, RTL lands unchecked",
                             landing_age_s);
    if (!p.empty()) {
        out.emplace_back("drone_landing", p);
    }
    return out;
}

// The onboard DAA arming check (drone_patrol) as a surveillance problem: "" while it is in force. PX4 v1.18 drops
// it silently when drone_patrol stops answering (drone_patrol/registration_watch.hpp): either drone_patrol's fresh
// heartbeat says so, or drone_patrol itself has gone quiet (patrol_age_s > ONBOARD_NODE_STALE_S), which takes the
// check with it.
inline std::string daa_gate_problem(bool patrol_fresh, bool daa_check_registered, const std::string& problem,
                                    double patrol_age_s = 0.0) {
    const std::string gone = onboard_node_problem("drone_patrol", "onboard DAA arming check gone", patrol_age_s);
    if (!gone.empty()) {
        return gone;
    }
    if (!patrol_fresh || daa_check_registered) {
        return "";
    }
    return problem.empty() ? std::string("onboard DAA arming check not in force") : problem;
}

inline TrafficDecision choose_traffic_action(const TrafficDecisionInput& in) {
    using TA = drone_interfaces::msg::TrafficAvoidance;
    using TC = drone_interfaces::msg::TrafficConflict;
    using VS = px4_msgs::msg::VehicleStatus;

    TrafficDecision out;
    if (!in.has_warning && !in.surveillance_lost) {
        return out;
    }

    // 0. PX4 landed state unknown (e.g. PX4 data stale): not "on the ground", and nothing to command against.
    if (!in.landed_state_unknown.empty()) {
        if (in.has_warning) {
            out.valid = true;
            out.action = TA::ACTION_NONE;
            out.phase = TA::PHASE_ALERT_ONLY;
            out.reason = in.landed_state_unknown + "; no manoeuvre sent";
        }
        return out;
    }

    // 1. Disarmed or not airborne -> never command on the ground.
    if (!in.armed || !in.airborne) {
        if (in.has_warning) {
            out.valid = true;
            out.action = TA::ACTION_NONE;
            out.phase = TA::PHASE_ALERT_ONLY;
            out.reason = "on the ground";
        }
        return out;
    }

    // 2. Manual pilot mode -> pilot has authority.
    if (is_manual_pilot_mode(in.raw_nav_state)) {
        if (in.has_warning) {
            out.valid = true;
            out.action = TA::ACTION_NONE;
            out.phase = TA::PHASE_ALERT_ONLY;
            out.reason = "pilot flying";
        }
        return out;
    }

    // 3. Active PX4 failsafe -> PX4 failsafe has authority.
    if (in.px4_failsafe) {
        std::string joined;
        for (size_t i = 0; i < in.failsafe_reasons.size(); ++i) {
            if (i > 0) joined += ", ";
            joined += in.failsafe_reasons[i];
        }
        if (joined.empty()) joined = "active";
        out.valid = true;
        out.action = TA::ACTION_NONE;
        out.phase = TA::PHASE_ALERT_ONLY;
        out.reason = "PX4 failsafe " + joined + " has authority";
        return out;
    }

    // 4. Already landing or terminated -> alert only.
    if (is_landing_or_terminal_mode(in.raw_nav_state)) {
        if (in.has_warning) {
            out.valid = true;
            out.action = TA::ACTION_NONE;
            out.phase = TA::PHASE_ALERT_ONLY;
            out.reason = "already landing";
        }
        return out;
    }

    // 9. Surveillance lost while airborne in a job/auto mode (no active warning).
    if (!in.has_warning) {
        const std::string why = in.surveillance_problem.empty()
            ? std::string("surveillance lost")
            : ("surveillance lost: " + in.surveillance_problem);
        out.valid = true;
        if (in.bvlos_mode && in.surveillance_lost_s >= in.lost_grace_s &&
            in.raw_nav_state != VS::NAVIGATION_STATE_AUTO_RTL) {
            out.action = TA::ACTION_RTL;
            out.phase = TA::PHASE_START;
            out.reason = why;
        } else {
            out.action = TA::ACTION_NONE;
            out.phase = TA::PHASE_ALERT_ONLY;
            out.reason = why;
        }
        return out;
    }

    // 5. Takeoff while still below the site floor -> land back onto the pad directly below.
    if (is_takeoff_mode(in.raw_nav_state) && in.floor_known && std::isfinite(in.floor_m) && in.floor_m > 0.0f &&
        std::isfinite(in.height_above_home) && in.height_above_home < in.floor_m) {
        out.valid = true;
        out.action = TA::ACTION_LAND;
        out.phase = TA::PHASE_START;
        out.reason = "traffic during takeoff below site floor";
        return out;
    }

    // 6. Aircraft below the drone by more than the datum uncertainty margin (current or at LoWC entry) -> HOLD.
    if (in.alt_datum != TC::DATUM_UNKNOWN && std::isfinite(in.rel_alt_m)) {
        const float margin = datum_vertical_margin_m(in.alt_datum);
        const float t_entry = (std::isfinite(in.time_to_loss_of_wc_s) && in.time_to_loss_of_wc_s > 0.0f)
            ? in.time_to_loss_of_wc_s
            : 0.0f;
        const float vr = std::isfinite(in.vertical_rate_mps) ? in.vertical_rate_mps : 0.0f;
        const float dz_entry = in.rel_alt_m + vr * t_entry;
        if (in.rel_alt_m < -margin || dz_entry < -margin) {
            out.valid = true;
            out.action = TA::ACTION_HOLD;
            out.phase = TA::PHASE_START;
            out.reason = "aircraft below drone";
            return out;
        }
    }

    // 7. Aircraft above, co-altitude/within margin, or unknown altitude, and above floor + 2 m -> DESCEND_HOLD.
    const bool home_ok = in.home_valid && std::isfinite(in.home_alt_amsl);
    const bool floor_ok = in.floor_known && std::isfinite(in.floor_m) && in.floor_m > 0.0f;
    const bool height_ok = std::isfinite(in.height_above_home);
    if (home_ok && floor_ok && height_ok && in.height_above_home > in.floor_m + kFloorDescentHysteresisM) {
        out.valid = true;
        out.action = TA::ACTION_DESCEND_HOLD;
        out.phase = TA::PHASE_START;
        out.target_alt_amsl_m = in.home_alt_amsl + in.floor_m;
        out.reason = "descend to site floor";
        return out;
    }

    // 8. At/below floor + 2 m, or Home/floor/height unknown -> HOLD at current altitude with explicit reason.
    out.valid = true;
    out.action = TA::ACTION_HOLD;
    out.phase = TA::PHASE_START;
    if (!home_ok) {
        out.reason = "PX4 Home unknown";
    } else if (!floor_ok) {
        out.reason = "site floor unknown";
    } else if (!height_ok) {
        out.reason = "height above Home unknown";
    } else {
        out.reason = "already at or below site floor";
    }
    return out;
}

// The built-in modes PX4 v1.18 won't arm in: mode_req_prevent_arming (commander/ModeUtil/mode_requirements.cpp:
// 148 RTL, 157 Descend, 160 Termination, 187 Land, 194 Follow, 202 Precland, 209 Orbit), failed by
// ModeChecks::checkArmingRequirement (HealthAndArmingChecks/checks/modeCheck.cpp, "Mode not suitable for
// arming"), so pre_flight_checks_pass = canArm(nav_state) stays false there (Commander.cpp:2059) and an arm request
// is denied (Commander.cpp:717-724). A disarmed vehicle stays in the mode until another one is selected.
inline bool px4_mode_prevents_arming(uint8_t nav_state) {
    using VS = px4_msgs::msg::VehicleStatus;
    switch (nav_state) {
        case VS::NAVIGATION_STATE_AUTO_RTL:
        case VS::NAVIGATION_STATE_DESCEND:
        case VS::NAVIGATION_STATE_TERMINATION:
        case VS::NAVIGATION_STATE_AUTO_LAND:
        case VS::NAVIGATION_STATE_AUTO_FOLLOW_TARGET:
        case VS::NAVIGATION_STATE_AUTO_PRECLAND:
        case VS::NAVIGATION_STATE_ORBIT:
            return true;
        default:
            return false;
    }
}

}  // namespace safety
}  // namespace drone_core
