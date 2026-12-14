# ExpressLRS firmware

This is an upstream ExpressLRS checkout used by the OpenRX receiver family.
Work here only for an explicit firmware/build task. The OpenRX ExpressLRS
target definitions live in one place, `firmware/` of the OpenRX hub
(`../../hardware/OpenRX`, OpenDrone-hw/OpenRX); hardware truth remains in the
`OpenRX-*` board repositories. To build, check out ExpressLRS/targets as
`src/hardware` and merge the hub files in as the hub's AGENTS.md describes;
the archived incutec-org/ExpressLRS-targets copy is not a source.

`src/hardware/` may be a separate, ignored ExpressLRS target-catalogue checkout;
it is not tracked by this repository. Inspect both Git states when that checkout
exists, follow upstream build and test instructions, and do not treat local
binaries or `user_defines.txt` as product requirements.
