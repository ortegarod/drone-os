// Shared geofence data model returned by GET /api/v1/geofence.
// Interactive editing lives in SettingsScreen (M7).

export interface RallyPoint {
  name: string;
  lat: number;
  lon: number;
  alt_m?: number;
}

export interface FenceInfo {
  fence: {
    inclusion: [number, number][];
    exclusions: [number, number][][];
    max_altitude_m: number;
    min_cruise_altitude_m?: number;
    rtl_return_alt_m?: number;
    rally_points?: RallyPoint[];
    updated?: string;
    by?: string;
  } | null;
  drones: Record<
    string,
    {
      applies: boolean;
      onboard: boolean | null;
      onboard_error?: string | null;
      hash?: string | null;
      configured_hash?: string;
      points?: number | null;
      rally_points?: number | null;
      rtl_return_alt_m?: number | null;
    }
  >;
}
