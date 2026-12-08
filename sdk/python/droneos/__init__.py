"""DroneOS Python SDK: fly DroneOS drones through the fleet API."""

from .client import Client, DroneError
from .drone import (Drone, fleet, flight, flights, geofence, geofence_synced, set_cruise_floor, set_geofence,
                    set_rally_points, sync_geofence, wait_geofence_synced)

__all__ = ["Client", "Drone", "DroneError", "fleet", "flight", "flights", "geofence", "geofence_synced",
           "set_cruise_floor", "set_geofence", "set_rally_points", "sync_geofence", "wait_geofence_synced"]
