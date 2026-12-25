Five systems of Gazebo Jetty (gz-sim 10), copied from https://github.com/gazebosim/gz-sim (Apache-2.0, `LICENSE`), and built here
against Harmonic's libraries. Unchanged but for two places in `LookupWheelSlip.cc`, marked with "robosim":

- `DriveToPoseController`, `LookupWheelSlip`: Harmonic does not have them.
- `WheelSlip`: with the parameters that `LookupWheelSlip` changes.
- `Hydrodynamics`: Harmonic's gives the Coriolis forces of the water that moves along the wrong sign.
- `JointController`: `<disable_braking>`, and joints in nested models by their full name.
