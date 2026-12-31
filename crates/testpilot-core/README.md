# testpilot-core

This crate contains the core of the logic for `testpilot`.

This crate defines two interfaces:

- the trait `Simulator` which describes the layer between testpilot and the
  simulator I/O (in this case MSFS).
- the trait `Aircraft` which describes the layer between testpilot and the
  aircraft specific configuration logic used for initialisation.
