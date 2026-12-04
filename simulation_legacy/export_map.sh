#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Pick up Orin agent .env so console "导出" uses the same localization-ready defaults.
if [[ -f "$ROOT/../robot_agent/.env" ]]; then
  set -a
  # shellcheck disable=SC1091
  source "$ROOT/../robot_agent/.env"
  set +a
fi
# shellcheck disable=SC1091
source "$ROOT/dimos_cli.sh"
dimos_aarch64_preload
# Prefer pysqlite3 (SQLite >= 3.45 jsonb) for map.db. System sitecustomize
# shadows venv sitecustomize; PYTHONPATH shim + venv .pth both inject before DimOS.
SHIM="$ROOT/.pysqlite3_shim"
mkdir -p "$SHIM"
if [[ ! -f "$SHIM/sitecustomize.py" ]]; then
  cat >"$SHIM/sitecustomize.py" <<'PY'
try:
    import pysqlite3 as _pysqlite3
    import sys
    sys.modules["sqlite3"] = _pysqlite3
    sys.modules["sqlite3.dbapi2"] = _pysqlite3.dbapi2
except ImportError:
    pass
PY
fi
# Drop ROS PYTHONPATH (can shadow packages); keep only the pysqlite3 shim.
export PYTHONPATH="$SHIM"
SQLITE_HOOK_INFO="$("$ROOT/.venv/bin/python" -c 'import sqlite3; c=sqlite3.connect(":memory:"); c.execute("select jsonb(?)", ("{}",)); print(sqlite3.sqlite_version)' 2>/dev/null || true)"
if [[ -z "$SQLITE_HOOK_INFO" ]]; then
  echo "pysqlite3 jsonb hook failed (need pysqlite3-binary in .venv for map.db)." >&2
  exit 2
fi
echo "sqlite3 hook: ${SQLITE_HOOK_INFO} (pysqlite3)"
# Full `dimos` CLI currently hits a typer issubclass error on this host; map_app works.
# Always re-bind sqlite3 to pysqlite3 before importing DimOS.
dimos_map() {
  # Usage: dimos_map global DATASET [flags...]
  "$ROOT/.venv/bin/python" - "$@" <<'PY'
import pysqlite3
import sys

sys.modules["sqlite3"] = pysqlite3
sys.modules["sqlite3.dbapi2"] = pysqlite3.dbapi2
from dimos.cli.commands.map import map_app

sys.argv = ["map", *sys.argv[1:]]
raise SystemExit(map_app())
PY
}
DB="${1:?Usage: export_map.sh RECORDING.db OUTPUT.pc2.lcm}"
OUT="${2:?Usage: export_map.sh RECORDING.db OUTPUT.pc2.lcm}"

if [[ ! -f "$DB" ]]; then
  echo "Recording not found: $DB" >&2
  exit 1
fi

mkdir -p "$(dirname "$OUT")"
cd "$ROOT"
STEM="$(basename "${DB%.db}")"
RRD="${OUT%.pc2.lcm}.rrd"
# libgomp is already on the Orin. The Jetson error is static TLS load order,
# fixed by LD_PRELOAD in dimos_aarch64_preload, not by reinstalling the library.
# Official map export uses CUDA:0. A leftover DIMOS_MAP_DEVICE=CPU:0 must not
# keep the rebuild on CPU when this Open3D can see the GPU.
# Set DIMOS_MAP_FORCE_CPU=1 to force CPU anyway.
if [[ "${DIMOS_MAP_FORCE_CPU:-0}" == "1" ]]; then
  DEVICE="CPU:0"
else
  DEVICE="$("$ROOT/.venv/bin/python" -c "
import open3d as o3d
cuda = o3d.core.cuda.is_available() and o3d.core.cuda.device_count() > 0
print('CUDA:0' if cuda else 'CPU:0')
" 2>/dev/null || echo "${DIMOS_MAP_DEVICE:-CPU:0}")"
fi
if [[ "$DEVICE" != "CUDA:0" ]]; then
  echo "Open3D CUDA is not available in this venv; exporting on ${DEVICE}." >&2
  echo "Installing libgomp again will not enable the GPU. The wheel has no CUDA device." >&2
else
  echo "Open3D CUDA is available; exporting on CUDA:0."
fi
# Defaults tuned for Mid-360 localization: denser keyframes + finer voxels + denoise.
# Previous 0.05 / 0.3 kept ~10% of frames and produced ghosted walls.
VOXEL="${DIMOS_MAP_VOXEL:-0.03}"
PGO_TOL="${DIMOS_MAP_PGO_TOL:-0.08}"
EXTRA_MAP_ARGS=()
case "${DIMOS_MAP_FULL_PGO:-0}" in
  1|true|TRUE|yes|YES) EXTRA_MAP_ARGS+=(--full-pgo) ;;
esac
case "${DIMOS_MAP_DENOISE:-1}" in
  1|true|TRUE|yes|YES) EXTRA_MAP_ARGS+=(--denoise) ;;
esac

# --export-pc2 implies --pgo in DimOS 0.0.15, which requires gtsam.
if ! "$ROOT/.venv/bin/python" -c "import gtsam" >/dev/null 2>&1; then
  echo "gtsam is required for .pc2.lcm export. On Orin: simulation_legacy/.venv/bin/python -m pip install 'gtsam==4.3.0'" >&2
  exit 2
fi
# Open3D on Jetson needs libgomp preload (dimos_aarch64_preload above). Do not call bare `dimos`.
echo "Exporting localization cloud and planning graph (voxel=${VOXEL}, pgo-tol=${PGO_TOL}, device=${DEVICE}, extras=${EXTRA_MAP_ARGS[*]:-none})..."
REPO_ROOT="$(cd "$ROOT/.." && pwd)"
SITE="$("$ROOT/.venv/bin/python" -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')"
"$ROOT/.venv/bin/python" "$REPO_ROOT/scripts/apply_loop_radius_patch.py" "$SITE"
"$ROOT/.venv/bin/python" "$REPO_ROOT/scripts/apply_loop_submap_patch.py" "$SITE"
"$ROOT/.venv/bin/python" "$REPO_ROOT/scripts/apply_loop_icp_patch.py" "$SITE"
"$ROOT/.venv/bin/python" "$REPO_ROOT/scripts/apply_loop_spread_patch.py" "$SITE"
"$ROOT/.venv/bin/python" "$REPO_ROOT/scripts/apply_loop_skip_kf_patch.py" "$SITE"
# Dense-ends last so earlier loop patches cannot overwrite corridor share / omit.
"$ROOT/.venv/bin/python" "$REPO_ROOT/scripts/apply_loop_dense_ends_patch.py" "$SITE"
"$ROOT/.venv/bin/python" "$REPO_ROOT/scripts/apply_map_skip_ts_patch.py" "$SITE"
"$ROOT/.venv/bin/python" "$REPO_ROOT/scripts/apply_map_skip_raw_patch.py" >&2 || true
"$ROOT/.venv/bin/python" "$REPO_ROOT/scripts/apply_export_shared_graph_patch.py" "$SITE/dimos/mapping/cli/map.py"
# Optional: skip a keyframe stretch (no loop ICP; drop that lidar from the cloud).
if [[ -n "${DIMOS_SKIP_KF_LO:-}" && -n "${DIMOS_SKIP_KF_HI:-}" ]]; then
  SKIP_EVAL="$("$ROOT/.venv/bin/python" "$REPO_ROOT/scripts/kf_skip_window.py" "$DB" \
    "$DIMOS_SKIP_KF_LO" "$DIMOS_SKIP_KF_HI")"
  eval "$SKIP_EVAL"
  : "${DIMOS_SKIP_TS_LO:?kf_skip_window did not set DIMOS_SKIP_TS_LO}"
  : "${DIMOS_SKIP_TS_HI:?kf_skip_window did not set DIMOS_SKIP_TS_HI}"
  echo "Skipping keyframes [${DIMOS_SKIP_KF_LO}, ${DIMOS_SKIP_KF_HI}) ts=[${DIMOS_SKIP_TS_LO}, ${DIMOS_SKIP_TS_HI})"
  export DIMOS_SKIP_KF_LO DIMOS_SKIP_KF_HI DIMOS_SKIP_TS_LO DIMOS_SKIP_TS_HI
fi
MAP_ARGS=(--no-gui --device "$DEVICE" --voxel "$VOXEL" --pgo-tol "$PGO_TOL")
# Shared-graph map.db needs the offline PoseGraph from --pgo, so always run
# --pgo --export --export-pc2 together (parallel --export without --pgo cannot).
export DIMOS_MAP_SKIP_RAW="${DIMOS_MAP_SKIP_RAW:-1}"
# Keep all flags on one argv list so an empty EXTRA_MAP_ARGS cannot break the line.
MAP_CMD=(global "$DB" --pgo --export --export-pc2 "${MAP_ARGS[@]}")
if ((${#EXTRA_MAP_ARGS[@]})); then
  MAP_CMD+=("${EXTRA_MAP_ARGS[@]}")
fi
MAP_CMD+=(--out "$RRD")
dimos_map "${MAP_CMD[@]}"

SOURCE="$ROOT/${STEM}.pc2.lcm"
if [[ -f "$SOURCE" && "$SOURCE" != "$OUT" ]]; then
  mv -f "$SOURCE" "$OUT"
fi
if [[ ! -f "$OUT" ]]; then
  echo "DimOS did not write $OUT (looked for $SOURCE)." >&2
  exit 1
fi
# dimos writes ./<recording>.map.db in the working directory (unitree-go2 --map-file).
MAPDB_SRC="$ROOT/${STEM}.map.db"
MAPDB_OUT="${OUT%.pc2.lcm}.map.db"
if [[ -f "$MAPDB_SRC" && "$MAPDB_SRC" != "$MAPDB_OUT" ]]; then
  mv -f "$MAPDB_SRC" "$MAPDB_OUT"
fi
if [[ ! -f "$MAPDB_OUT" ]]; then
  echo "DimOS did not write $MAPDB_OUT (looked for $MAPDB_SRC)." >&2
  echo "Long-range patrol planning needs this pose graph next to the point cloud." >&2
  exit 1
fi
echo "Exported $OUT"
echo "Exported $MAPDB_OUT"
