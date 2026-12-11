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

### torus demo (MuJoCo)

the C-space of a 2R arm is a torus. two arms move between the same poses: red uses naive interpolation and green takes the shortest path on T2 (`wrapToPi`). the donut shows each arm's (th1, th2) as a point on the torus.

![torus demo](ch02/arm2r/docs/torus.gif)

```sh
cd ch02/arm2r
cmake -S . -B build -DARM2R_BUILD_VIZ=ON && cmake --build build
./build/torus_demo
./build/torus_demo --record docs/torus.mp4 --seconds 12
```

## ch03 - rigid-body motions

SO(3) rotations: `RotX`, `RotY`, `RotZ` and an `isSO3` check (orthonormal columns, det = +1). tests cover rejecting reflections, right-hand-rule axis order, non-commutativity, and closure under multiplication.

so(3) and exponential coordinates: `skew` / `unskew` for the [w] matrix, `RotInv`, `AxisAng3`, `MatrixExp3` (Rodrigues' formula) and `MatrixLog3` (with the theta = 0 and theta = pi cases). tests check [w]p = w x p, exp/log round trips, and the Modern Robotics library examples.

SE(3) transforms: `RpToTrans`, `TransToRp`, `TransInv`, `isSE3`, and `VecTose3` / `se3ToVec` for twists. tests cover T⁻¹T = I, the inverse position not being just -p, and rejecting bad bottom rows, scaled rotations and reflections.

needs Eigen3. googletest is fetched by CMake.

```sh
cd ch03/rigid
cmake -S . -B build && cmake --build build
ctest --test-dir build --output-on-failure
./build/spin_demo
./build/expm_diag
```
