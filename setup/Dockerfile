# Isaac Sim 5.1.0 + Pegasus (editable install; run.sh mounts the same Pegasus source at the same path).
# Build context = the PegasusSimulator clone (see setup.sh).
FROM nvcr.io/nvidia/isaac-sim:5.1.0
USER root
ENV ISAACSIM_PATH=/isaac-sim
COPY extensions /isaac-sim/drone_ws/PegasusSimulator/extensions
RUN cd /isaac-sim/drone_ws/PegasusSimulator/extensions \
 && /isaac-sim/python.sh -m pip install --no-cache-dir --editable pegasus.simulator
