#!/usr/bin/env bash
# Builds the separate "ODC" runtime on the duck, next to the existing one, without touching it:
#
#   ~/odc/runtime           copy of ~/Open_Duck_Mini_Runtime (no venv, no .bak files)
#   ~/odc/.venv             its own venv (packages copied from the old venv, runtime installed editable from the copy)
#   ~/odc/duck_config.json  its own config (first run: copy of ~/duck_config.json; never overwritten later)
#   ~/odc/calib             the calibration wizard (state in ~/odc/calib_state)
#   ~/odc/walk              the walk controller page
#
# The copy is patched so that it reads $DUCK_CONFIG instead of ~/duck_config.json and uses
# /dev/shm/odc_* instead of /dev/shm/tnkr_*, so the two runtimes never share a file.
# Re-running refreshes the code (runtime copy, calib, walk) and keeps config + calibration state.
set -euo pipefail
SRC="$HOME/Open_Duck_Mini_Runtime"
ODC="$HOME/odc"
STAGE="$HOME/odc_upload"          # where the laptop scp'd calib/ and odc/
mkdir -p "$ODC" "$ODC/calib_state"

echo "== runtime copy"
if [ ! -d "$ODC/runtime" ]; then
  rsync -a --exclude .venv --exclude '*.bak*' --exclude '__pycache__' --exclude '*.egg-info' \
        "$SRC/" "$ODC/runtime/"
  R="$ODC/runtime"
  # own shm namespace
  grep -rl --include='*.py' '/dev/shm/tnkr_' "$R/mini_bdx_runtime" "$R/scripts" | xargs -r sed -i 's#/dev/shm/tnkr_#/dev/shm/odc_#g'
  # own config path ($DUCK_CONFIG, default stays ~/duck_config.json)
  M="$R/mini_bdx_runtime/mini_bdx_runtime"
  sed -i 's#f"{HOME_DIR}/duck_config.json"#os.environ.get("DUCK_CONFIG", f"{HOME_DIR}/duck_config.json")#g' \
      "$M/duck_config.py" "$R/scripts/v2_rl_walk_mujoco.py"
  sed -i 's#os.path.expanduser("~/duck_config.json")#os.path.expanduser(os.environ.get("DUCK_CONFIG", "~/duck_config.json"))#g' \
      "$M/raw_imu.py" "$M/scs_antennas.py"
  "$HOME/odc/.venv/bin/python" "$STAGE/odc/patch_head_speed.py" "$R/scripts/v2_rl_walk_mujoco.py" 2>/dev/null || python3 "$STAGE/odc/patch_head_speed.py" "$R/scripts/v2_rl_walk_mujoco.py"
  echo "ODC copy of $SRC made $(date -Is); patched: DUCK_CONFIG env, /dev/shm/odc_*" > "$R/ODC_COPY.txt"
else
  echo "   exists, kept (delete ~/odc/runtime to re-copy)"
fi

echo "== venv"
if [ ! -x "$ODC/.venv/bin/python" ]; then
  python3 -m venv "$ODC/.venv"
  OLD_SP=$("$SRC/.venv/bin/python" -c 'import site;print(site.getsitepackages()[0])')
  NEW_SP=$("$ODC/.venv/bin/python" -c 'import site;print(site.getsitepackages()[0])')
  rsync -a --exclude '__editable__*' --exclude 'mini_bdx_runtime*' --exclude 'mini-bdx-runtime*' \
        --exclude '__pycache__' "$OLD_SP/" "$NEW_SP/"
  rm -f "$NEW_SP"/__editable__*mini_bdx* "$NEW_SP"/*mini_bdx_runtime*.pth
  "$ODC/.venv/bin/pip" install -q --no-deps --no-build-isolation -e "$ODC/runtime"
  "$ODC/.venv/bin/pip" install -q flask
fi
"$ODC/.venv/bin/python" -c 'import mini_bdx_runtime, rustypot, pypot, onnxruntime, flask; print("   imports ok:", mini_bdx_runtime.__path__[0])'

echo "== config"
if [ ! -f "$ODC/duck_config.json" ]; then
  cp "$HOME/duck_config.json" "$ODC/duck_config.json"
  echo "   created from ~/duck_config.json"
else
  echo "   exists, kept"
fi

echo "== apps"
if [ -d "$STAGE/calib" ]; then
  rsync -a --delete --exclude calibration.json --exclude 'server.log' --exclude fake_state "$STAGE/calib/" "$ODC/calib/"
fi
if [ -d "$STAGE/odc" ]; then
  mkdir -p "$ODC/walk"
  rsync -a "$STAGE/odc/walk/" "$ODC/walk/"
  install -m 755 "$STAGE/odc/odc.sh" "$ODC/odc.sh"
fi
echo "done. Use ~/odc/odc.sh"
