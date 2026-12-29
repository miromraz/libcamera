# CAMSS camera inputs

For Pixel 4a LTE (`sunfish`) or Galaxy A52 4G (`a52q`) vendor files, follow [the camera agent instructions](https://github.com/miromraz/bengalos-camera/blob/main/AGENTS.md#where-to-get-proprietary-camera-files). The [download guide](https://github.com/miromraz/bengalos-camera/tree/main/proprietary) lists the reference builds and checksums for both devices.

With sibling checkouts, run the verification commands from `../bengalos-camera`. Keep vendor files and calibration outside both repositories and all prepared source trees. If an input is unavailable, report the affected check and continue with the [offline tests](TESTING.md) that need no private fixtures.
