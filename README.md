# Open Duck Mini: calibration, walking and phone dashboard

| Folder | What it is | On the duck |
|---|---|---|
| `odc/` | Setup scripts, service file, and the dashboard in `odc/walk`: walk/stand server, trained-policy runner, phone UI with 3D twin | `~/odc/walk` |
| `calib/` | Joint calibration tool | `~/odc/calib` |
| `runtime/` | Copy of `tnkrai/Open_Duck_Mini_Runtime` (branch `v2`, commit `9c69548`) with this project's changes | `~/odc/runtime` |
| `policy_training_brief.md` | Brief for training the push-recovery policy | |

Not in this repo: the robot's own `duck_config.json`, the HTTPS key and certificate, run recordings,
and the trained policies (`~/puppet_policy` on the duck).
