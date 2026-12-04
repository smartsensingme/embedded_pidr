#!/usr/bin/env sh
# Reproducibly fetch and pin the three mandatory reference repositories into .references/
# without modifying any external repositories or auto-updating to newer commits.
set -eu

SCRIPT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
REPO_ROOT="$(CDPATH= cd -- "$SCRIPT_DIR/.." && pwd)"
MANIFEST="$REPO_ROOT/tests/references/references.manifest"
DEST_DIR="${1:-$REPO_ROOT/.references}"

if [ ! -f "$MANIFEST" ]; then
    echo "ERROR: Manifest not found: $MANIFEST" >&2
    exit 1
fi

mkdir -p "$DEST_DIR"

while read -r name url commit; do
    case "$name" in
        ""|\#*) continue ;;
    esac

    target="$DEST_DIR/$name"
    if [ -d "$target/.git" ]; then
        current="$(git -C "$target" rev-parse HEAD 2>/dev/null || true)"
        if [ "$current" = "$commit" ]; then
            echo "[OK] $name already pinned at $commit"
            continue
        fi
        echo "[INFO] Updating $target to pinned commit $commit"
        git -C "$target" fetch --quiet origin
        git -C "$target" checkout --quiet --detach "$commit"
    else
        echo "[INFO] Cloning $name from $url into $target"
        git clone --quiet "$url" "$target"
        git -C "$target" checkout --quiet --detach "$commit"
    fi

    verified="$(git -C "$target" rev-parse HEAD)"
    if [ "$verified" != "$commit" ]; then
        echo "ERROR: $name commit mismatch: got $verified, expected $commit" >&2
        exit 1
    fi
    echo "[OK] $name verified at $verified"
done < "$MANIFEST"
