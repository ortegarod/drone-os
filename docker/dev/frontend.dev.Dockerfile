# === Frontend Dockerfile ===
#
# Builds and serves the DroneOS Command Center React UI.
#
# Runs as an unprivileged user with the host developer's uid/gid (default 1000:1000, the image's `node` user), so
# what it writes into the bind-mounted web_interface/frontend (dist/ from `npm run build`) stays owned by the host
# user and a host `npm run build` doesn't fail with EACCES. node_modules (the anonymous /app/node_modules volume) is
# created from this image, owned by the same user: vite writes node_modules/.vite-temp.
#
# Switching an existing container from the old root image: recreate its anonymous volume too, or the old root-owned
# node_modules stays: `docker compose ... up -d --build --renew-anon-volumes frontend`. A dist/ already written by
# root must go once: docker/dev/fix_ownership.sh.
#

FROM node:24-slim

ARG NODE_UID=1000
ARG NODE_GID=1000
RUN set -e; \
    if [ "$NODE_GID" != "$(id -g node)" ]; then groupmod -o -g "$NODE_GID" node; fi; \
    if [ "$NODE_UID" != "$(id -u node)" ]; then usermod -o -u "$NODE_UID" -g "$NODE_GID" node; fi; \
    mkdir -p /app && chown -R node:node /app /home/node

WORKDIR /app
USER node

# Install dependencies first (cached layer)
COPY --chown=node:node web_interface/frontend/package*.json ./
RUN npm ci

# Source is mounted at runtime for hot reload
# No COPY of source here - that would break hot reload

EXPOSE 3000

CMD ["npm", "start"]
