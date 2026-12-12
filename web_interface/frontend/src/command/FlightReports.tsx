// Shared flight report types returned by GET /api/v1/flights and /api/v1/flights/{id}.
// Interactive flight replay & FAA bundle UI lives in ReviewScreen (M6).

export interface FlightVersionStamp {
  stamp_status?: string | null;
  git_sha?: string | null;
  fleet_api_image_digest?: string | null;
  drone_core_git_sha?: string | null;
  drone_core_image_digest?: string | null;
  drone_core_build?: string | null;
  container_digests?: {
    fleet_api?: string | null;
    drone_core?: string | null;
  };
  onboard_modes?: string[];
  px4_params?: Record<string, number | string> | null;
  px4_params_sha256?: string | null;
  px4_params_source?: string | null;
  geofence_onboard_hash?: string | null;
  geofence_configured_hash?: string | null;
  onboard_backfilled?: boolean;
  backfilled_samples?: number;
  px4_ulog_file?: string | null;
  px4_ulog_sha256?: string | null;
  px4_ulog_status?: string | null;
  px4_ulog_status_warning?: string | null;
  px4_log_id?: number | string | null;
  px4_log_mtime_utc?: string | null;
}

export interface FlightRecordingInfo {
  source?: string;
  onboard_backfilled?: boolean;
  backfilled_samples?: number;
  samples_missing?: boolean;
  home_unknown?: boolean;
  interrupted?: boolean;
  truncated_lines?: number;
  unknown_arming_samples?: number;
  resumed_after_gap?: number | null;
  px4_ulog_file?: string | null;
  px4_ulog_sha256?: string | null;
  px4_ulog_size?: number | null;
  px4_ulog_bytes?: number | null;
  px4_ulog_status?: string | null;
  px4_ulog_download_s?: number | null;
  px4_ulog_rate_Bps?: number | null;
  px4_ulog_crosscheck?: string | null;
  px4_ulog_error?: string | null;
  px4_ulog_status_warning?: string | null;
  px4_log_id?: number | string | null;
  px4_log_mtime_utc?: string | null;
  onboard_flight_id?: string | null;
  onboard_events?: number;
  backfill_pending?: boolean;
}

export interface FlightFinding {
  code?: string;
  severity: 'CRITICAL' | 'WARNING' | 'INFO' | 'OK';
  subsystem: string;
  title: string;
  detail: string;
  recommendation: string;
}

export interface FlightEvent {
  time: string;
  operator: string;
  drone: string;
  command: string;
  args?: Record<string, any>;
  ok?: boolean;
  message?: string;
}

export interface FlightSeriesPoint {
  t: number;
  agl: number;
  amsl: number | null;
  mode: string;
  vz: number;
  roll: number;
  pitch: number;
  bat_v: number;
}

export interface FlightReport {
  id: string;
  drone: string;
  operator: string;
  version?: FlightVersionStamp;
  recording?: FlightRecordingInfo | null;
  px4_log_id?: number | string | null;
  px4_ulog_status?: string | null;
  px4_ulog_status_warning?: string | null;
  px4_ulog_file?: string | null;
  px4_ulog_size?: number | null;
  px4_ulog_sha256?: string | null;
  start_iso: string;
  end_iso: string;
  duration_s: number;
  airborne_s: number;
  samples_count: number;
  verdict: 'NOMINAL' | 'WARNING' | 'ANOMALY';
  headline: string;
  altitude: {
    commanded_agl_m: number | null;
    reported_max_agl_m: number | null;
    effective_peak_agl_m: number | null;
    overshoot_m: number | null;
    start_amsl_m: number | null;
    peak_amsl_m: number | null;
    end_amsl_m: number | null;
    amsl_drift_m: number | null;
  };
  dynamics: {
    max_horizontal_speed_mps: number;
    max_climb_rate_mps: number;
    max_descent_rate_mps: number;
    max_roll_deg: number;
    max_pitch_deg: number;
  };
  navigation: {
    gps_fix: string;
    satellites_min: number | null;
    satellites_max: number | null;
    hdop_max: number | null;
    vdop_max: number | null;
    h_acc_max_m: number | null;
    v_acc_max_m: number | null;
    untrusted_samples: number;
    position_invalid_samples: number;
    estimator_warnings: string[];
  };
  power: {
    start_v: number | null;
    min_v: number | null;
    end_v: number | null;
    voltage_sag_v: number | null;
    start_percent: number | null;
    end_percent: number | null;
  };
  failsafes: {
    triggered: boolean;
    reasons: string[];
  };
  findings: FlightFinding[];
  events: FlightEvent[];
  series?: FlightSeriesPoint[];
}
