learning robotics from the book "Modern Robotics" by Kevin Lynch.

## ch02 - configuration space

2R arm: angle wrapping, angular distance on S1, C-space distance on the torus T2, forward kinematics, and workspace sampling with a property test.

![2R workspace](ch02/arm2r/docs/workspace.png)

```sh
cd ch02/arm2r
cmake -S . -B build && cmake --build build
ctest --test-dir build --output-on-failure
./build/sample_workspace | python3 scripts/plot_workspace.py
```

## ch03 - rigid-body motions

SO(3) rotations: `RotX`, `RotY`, `RotZ` and an `isSO3` check (orthonormal columns, det = +1). tests cover rejecting reflections, right-hand-rule axis order, non-commutativity, and closure under multiplication.

```sh
cd ch03/rigid
cmake -S . -B build && cmake --build build
ctest --test-dir build --output-on-failure
```
