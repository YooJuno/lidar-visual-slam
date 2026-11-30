FROM ros:jazzy-ros-core

RUN apt-get update && apt-get install -y --no-install-recommends ros-jazzy-rtabmap \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends build-essential \
    && rm -rf /var/lib/apt/lists/*
