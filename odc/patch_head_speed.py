"""ODC runtime patch: the dashboard's head speed (/dev/shm/odc_head_speed.json) applies to every walk, not only
the old puppet mode. Idempotent: python patch_head_speed.py ~/odc/runtime/scripts/v2_rl_walk_mujoco.py"""
import sys

path = sys.argv[1]
src = open(path).read()
if "# ODC: head speed for every walk" in src:
    print("already patched")
    sys.exit(0)
a = "    def _poll_head_speed(self):\n        if not self.puppet:\n            return\n"
b = "    def _poll_head_speed(self):\n        # ODC: head speed for every walk (the dashboard's Head speed slider)\n"
c = "        if self.puppet:\n            self._poll_puppet_mode()\n        self._poll_config_reload()\n"
d = "        if self.puppet:\n            self._poll_puppet_mode()\n        else:\n            self._poll_head_speed()\n        self._poll_config_reload()\n"
assert src.count(a) == 1 and src.count(c) == 1, "walk script changed: patch by hand"
open(path, "w").write(src.replace(a, b).replace(c, d))
print("patched")
