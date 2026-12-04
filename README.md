# Mwendo

*Mwendo* (Swahili: "motion") is a physics engine.

See [ROADMAP.md](ROADMAP.md) for progress. **PBD implementation is in progress.**

Current work adds GPU ground-contact generation and projection, persistent SoA
contact storage, and mesh-edge distance-constraint data preparation. Distance
projection is unfinished: the requested `DistanceConstraint` shader is not yet
present, so the full application currently fails during physics pipeline setup.
See the roadmap's current implementation notes for remaining work.

Build and run the existing checks on macOS with the Xcode Metal toolchain:

```sh
cmake -S . -B cmake-build-debug -DBUILD_TESTING=ON
cmake --build cmake-build-debug
ctest --test-dir cmake-build-debug --output-on-failure
```

The ground-contact test exercises the contact kernels independently; passing it
does not validate the unfinished distance pipeline or full application startup.
