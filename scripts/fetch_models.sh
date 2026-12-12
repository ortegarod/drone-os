#!/usr/bin/env bash
# Fetch the model files listed in models/models.lock into a directory, each checked against its pinned SHA-256.
# A file already there with the right hash is kept; a wrong hash (download or existing file) fails with exit 1 and
# leaves nothing behind, so an image build stops instead of shipping a different model.
#
#   scripts/fetch_models.sh                      # into models/ (dev: docker-compose.object_detector.yml mounts it)
#   scripts/fetch_models.sh /workspace/models    # image builds (docker/prod/object_detector.Dockerfile)
#   MODELS_LOCK=other.lock scripts/fetch_models.sh DIR
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
dest="${1:-$here/models}"
lock="${MODELS_LOCK:-$here/models/models.lock}"
mkdir -p "$dest"

sha_of() { sha256sum "$1" | cut -d' ' -f1; }

n=0
while read -r sha name url; do
    case "$sha" in ''|'#'*) continue ;; esac
    if [ -z "${url:-}" ] || [ "${#sha}" != 64 ]; then
        echo "fetch_models: bad line in $lock: $sha $name $url" >&2
        exit 1
    fi
    n=$((n + 1))
    out="$dest/$name"
    if [ -f "$out" ]; then
        if [ "$(sha_of "$out")" = "$sha" ]; then
            echo "fetch_models: $name ok"
            continue
        fi
        echo "fetch_models: $out exists with a different SHA-256 than $lock pins; move it away first" >&2
        exit 1
    fi
    tmp="$(mktemp "$dest/.$name.XXXXXX")"
    if ! curl -fsSL --retry 3 -o "$tmp" "$url"; then
        rm -f "$tmp"
        echo "fetch_models: download failed: $url" >&2
        exit 1
    fi
    got="$(sha_of "$tmp")"
    if [ "$got" != "$sha" ]; then
        rm -f "$tmp"
        echo "fetch_models: SHA-256 mismatch for $name: got $got, $lock pins $sha" >&2
        exit 1
    fi
    chmod 644 "$tmp"
    mv "$tmp" "$out"
    echo "fetch_models: $name fetched"
done < "$lock"
[ "$n" -gt 0 ] || { echo "fetch_models: no models in $lock" >&2; exit 1; }
