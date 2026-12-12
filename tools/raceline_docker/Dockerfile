# Image for the global path (racing line) optimizer in src/Raceline-Optimization.
# The LIMO itself lacks scikit-image, quadprog, trajectory_planning_helpers and casadi;
# this image has them, so nothing is installed on the robot. Works on the LIMO (arm64) and laptops (amd64).
#
#   sudo docker build -t limo_raceline ~/Documents/limo_final/tools/raceline_docker
#
# Versions follow the laptop container (yspark98/limo:gazebo_humble) where the optimizer was tested,
# except matplotlib (3.3.1 has no Python 3.10 wheels; 3.6+ breaks result_plots.py fig.gca(projection=)) and
# scikit-image (0.25 needs numpy >= 1.24).
FROM python:3.10-slim

# git: trajectory_planning_helpers is installed from GitHub. gcc/g++: fallback if a package has no arm64 wheel.
RUN apt-get update \
 && apt-get install -y --no-install-recommends git gcc g++ \
 && rm -rf /var/lib/apt/lists/*

RUN pip install --no-cache-dir \
      numpy==1.23.5 scipy==1.15.3 matplotlib==3.5.3 scikit-image==0.24.0 scikit-learn==1.7.2 \
      pyyaml pillow quadprog==0.1.13 casadi==3.6.7 \
 && pip install --no-cache-dir --no-deps \
      "git+https://github.com/CL2-UWaterloo/trajectory_planning_helpers.git" \
 && python -c "import numpy, scipy, skimage, sklearn, quadprog, casadi, trajectory_planning_helpers; print('ok')"

# Same one-line fix as in the laptop container: new scipy rejects the (2, 1) spline point that
# trajectory_planning_helpers passes to euclidean() ("Input vector should be 1-D").
RUN f=$(python -c "import trajectory_planning_helpers, os; print(os.path.dirname(trajectory_planning_helpers.__file__))")/spline_approximation.py \
 && sed -i 's/^\(    \)s = interpolate.splev(t_glob, path)$/&\n\1s = np.squeeze(s)/' "$f" \
 && grep -q "s = np.squeeze(s)" "$f"

ENV MPLBACKEND=Agg HOME=/tmp
WORKDIR /work
