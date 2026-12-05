# Jenusan Ayathurai's simulation and bay assessment

This snapshot preserves Jenusan's [WP1 simulation and six test layouts](https://github.com/jenusan-a/Robotics_12/commit/1b17f56), [WP2 bay detection and clearance checks](https://github.com/jenusan-a/Robotics_12/pull/1), and [the find_bays interface](https://github.com/jenusan-a/Robotics_12/pull/2). It comes from the [original WP2 branch snapshot](https://github.com/jenusan-a/Robotics_12/tree/8aa03b263dab12e954f73516086be82494fbd985). Asset attribution is recorded in the [original model documentation](wp1-wp2/models/limo/README.md).

The original source and configuration are in [wp1-wp2](wp1-wp2), with its own [setup and scenario instructions](wp1-wp2/README.md). From that directory, the standalone offline checks run with `python3 -m unittest discover -s tests` (requires NumPy).

![Jenusan's original parking lot layout](wp1-wp2/docs/parking_lot.png)
