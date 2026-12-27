# ExpressLRS firmware

This is an upstream ExpressLRS checkout used by the OpenRX receiver family.
Work here only for an explicit firmware/build task. The OpenRX target
definitions live in one place, the OpenRX hub's `firmware/` folder
([OpenDrone-hw/OpenRX](https://github.com/OpenDrone-hw/OpenRX/tree/main/firmware));
hardware facts stay in the OpenRX board repositories.

`src/hardware/` may be a separate, ignored ExpressLRS target-catalogue checkout;
it is not tracked by this repository. Inspect both Git states when that checkout
exists, follow upstream build and test instructions, and do not treat local
binaries or `user_defines.txt` as product requirements.
