# Mwendo

*Mwendo* (Swahili: "motion") is a physics engine.

See [ROADMAP.md](ROADMAP.md) for progress. **PBD implementation is in progress.**

The GPU solver predicts particle positions, projects distance, bending and ground-contact constraints, and reconstructs velocity.

Build and run the existing checks on macOS with the Xcode Metal toolchain:

```sh
cmake -S . -B cmake-build-debug -DBUILD_TESTING=ON
cmake --build cmake-build-debug
ctest --test-dir cmake-build-debug --output-on-failure
```

The ground-contact test exercises the contact kernels independently.
