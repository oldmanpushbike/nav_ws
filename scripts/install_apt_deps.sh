#!/bin/bash
# Install system-level C++ dependencies for go2w_nav_ws (PermitNav).
# These are libraries that are NOT in conda-forge / robostack-jazzy,
# or where apt packages are preferred over conda for performance/compatibility.

set -e

echo "============================================================"
echo "  Installing system dependencies for PermitNav / go2w_nav_ws"
echo "  Target: Ubuntu 24.04 (works on 22.04 too)"
echo "============================================================"

sudo apt update

sudo apt install -y \
  cmake git build-essential pkg-config \
  libpcl-dev libeigen3-dev libopencv-dev libboost-all-dev \
  libyaml-cpp-dev libgoogle-glog-dev libgflags-dev \
  libtinyxml2-dev libvtk9-dev libqt5gui5 libqt5opengl5 libqt5widgets5 libqt5x11extras5 \
  qtbase5-dev qtbase5-dev-tools qt5-qmake \
  python3-pip python3-numpy python3-scipy python3-yaml python3-vtk9 \
  python3-pyqt5 python3-pil python3-setuptools

# Open3D C++ dev files for jie_octomap (find_package(Open3D REQUIRED))
if apt-cache show libopen3d-dev >/dev/null 2>&1; then
  sudo apt install -y libopen3d-dev
else
  echo "WARNING: libopen3d-dev not in apt. Build Open3D from source."
fi

# rosdep init (idempotent)
if [ ! -d /etc/ros/rosdep/sources.list.d ]; then
  sudo rosdep init || true
fi
rosdep update || true

echo "============================================================"
echo "  apt dependencies installed."
echo "============================================================"