#!/bin/bash
# Install the files staged in ~/odc/walk/.staged and restart the dashboard, only while nothing runs.
# Backs up the current files first, copies to ~/odc and the ~/odc_upload mirror, syncs to the SD card
# and checks every copy byte for byte (a power cut right after a copy once corrupted files).
set -e
cd ~/odc/walk
st=$(curl -s --max-time 4 localhost:5003/api/status || true)
if [ -n "$st" ] && echo "$st" | ~/odc/.venv/bin/python -c 'import json,sys; d=json.load(sys.stdin); sys.exit(0 if (d["walking"] or d["standing"]) else 1)'; then
  echo "REFUSED: a walk or stand is running. Stop it first."; exit 2
fi
stamp=$(date +%Y%m%d-%H%M%S)
mkdir -p ".backup-$stamp/www"
files="walk_server.py policy_runner.py www/app.js www/app.css www/index.html"
for f in $files; do [ -f "$f" ] && cp -p "$f" ".backup-$stamp/$f"; done
for f in $files; do
  cp ".staged/$f" "$f"
  [ -d ~/odc_upload/odc/walk ] && mkdir -p ~/odc_upload/odc/walk/www && cp ".staged/$f" ~/odc_upload/odc/walk/"$f"
done
sync
for f in $files; do
  cmp -s ".staged/$f" "$f" || { echo "MISMATCH $f"; exit 3; }
done
~/odc/.venv/bin/python -m py_compile walk_server.py policy_runner.py
systemctl --user restart odc-dashboard
sleep 4
systemctl --user is-active odc-dashboard
curl -s -o /dev/null -w "http %{http_code}\n" localhost:5003/
curl -sk -o /dev/null -w "https %{http_code}\n" https://localhost:5443/
echo "installed; backup in ~/odc/walk/.backup-$stamp"
