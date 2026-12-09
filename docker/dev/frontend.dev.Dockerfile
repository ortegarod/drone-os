# === Frontend Dockerfile ===
#
# Builds and serves the DroneOS Command Center React UI.
#

FROM node:24-slim

WORKDIR /app

# Install dependencies first (cached layer)
COPY web_interface/frontend/package*.json ./
RUN npm ci

# Source is mounted at runtime for hot reload
# No COPY of source here - that would break hot reload

EXPOSE 3000

CMD ["npm", "start"]
