FROM ros:noetic-ros-base

ENV DEBIAN_FRONTEND=noninteractive
# Evita que scripts do workspace tentem usar o .venv do host (Ubuntu 22.04) dentro do container
ENV CRAZYFLIE_SEM_REEXEC=1

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip \
    python3-tk \
    ros-noetic-std-msgs \
    ros-noetic-geometry-msgs \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir --upgrade "numpy>=1.20,<1.27" scipy matplotlib pygame

WORKDIR /workspace

RUN echo "source /opt/ros/noetic/setup.bash" >> /root/.bashrc

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
