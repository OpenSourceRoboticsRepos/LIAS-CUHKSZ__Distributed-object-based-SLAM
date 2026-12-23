# CLAUDE.md

Notes for working in this repository.

## What it is

Code of "Distributed Invariant Kalman Filter for Object-level Multi-robot Pose SLAM"
(ICRA 2025, arXiv 2409.09410). Several robots estimate their own trajectory and the
6-DOF poses of static objects; neighbours exchange estimates, which are fused with
covariance intersection (CI). MATLAB live scripts, a few Python helpers and a
CoppeliaSim scene. There is no package, test suite or licence file.

## Layout

- `matlab_scripts/main1.mlx`: simulation (Table I). Methods: 1 DInCIKFc, 2 DInCIKF,
  3 SCI on Lie groups, 4 InEKF, 5 local odometry; choose them in the vector `Method`,
  the data in `datasetname`.
- `matlab_scripts/main2.mlx`: YCB-Video (Table II).
- `InEKF/`: propagation and object update with the right invariant error
  `log(X inv(X_est))`; tangent vectors are ordered rotation, position(, velocity).
- `CI/`: `fastCI.m` (fusion of the neighbours), `conventionalCI.m` (fusion with the own
  estimate, fixed `omega=0.9994`), `SCI_Liegroup.m` (baseline).
- `ObjectPoseFusion/Refine_obj_pose.m`: fusion of common objects once 20 neighbour
  estimates are stored.
- `dataset/*.mat`: stored data. `data_6666` is Simulation 1 of the paper; `ycbvnimu7`,
  `ycbvnimu22`, `ycbvnimu27f` are the YCB-Video sequences 7, 22, 27.
- `Scenes/`, `gendata_helper/`, `YCBV_helper/`: scripts that made the data.
- `Evaluation/`: `ATE*.m` (mean error norms), NEES scripts.

An `.mlx` file is a zip archive; the code is in `matlab/document.xml`.

## Run without MATLAB (Docker)

    docker build -t dincikf:demo .
    docker run --rm dincikf:demo          # main1 with DInCIKFc, main2 for 3 sequences
    docker run --rm dincikf:demo full     # all the methods of Table I

- `Dockerfile`: GNU Octave 9.4; extracts the live scripts at build time.
- `docker/mlx2m.py`: `.mlx` to `.m`, code unchanged.
- `docker/prepare.py`: sets data set, methods and initial deviation in a copy.
- `docker/shims/`: stand-ins for Aerospace Toolbox functions, `fminbnd` with extra
  arguments, and empty drawing functions.
- `docker/evaluate.m`: errors per robot and object, NEES, CSV curves.
- `docker/pdf_curve.py`, `docker/compare_curve.py`: compare with the authors' PDF curve.
- `docker/check.py`: limits and the line `[demo] RESULT: PASS|FAIL`.
- `docker/new_noise.m`: draws new noise for a simulation data set.
