FROM python:3.13-slim

WORKDIR /app
COPY fleet_api/requirements.txt /app/requirements.txt
RUN pip install --no-cache-dir -r requirements.txt
ARG DRONEOS_GIT_SHA=unknown
ENV DRONEOS_GIT_SHA=${DRONEOS_GIT_SHA}
COPY config/sim/px4_params.txt /app/config/sim/px4_params.txt
COPY src/traffic_bridge/daa_geometry.py /app/daa_geometry.py
COPY fleet_api/app.py fleet_api/fleet.py fleet_api/flights.py fleet_api/jobs.py fleet_api/accounts.py fleet_api/geofence.py fleet_api/traffic.py fleet_api/preflight.py /app/
COPY config/bvlos_release.json /app/config/bvlos_release.json

# Localhost by default: clients on this host use 127.0.0.1:8090, browsers go through the frontend server.
ENV FLEET_API_BIND=127.0.0.1
CMD uvicorn app:app --host "$FLEET_API_BIND" --port 8090
