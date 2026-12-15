# testpilot-msfs

This crate contains the glue between testpilot and msfs. It contains all the
MSFS I/O logic made of reading and writing variables including reading simulator
time and writing simulator wind.

It implements the trait `Simulator` in `testpilot-core`.
