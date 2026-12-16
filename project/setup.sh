#!/bin/bash
# MINE. One-time setup, exactly as it was run for the video. Everything lands inside project/; nothing system-wide.
#   - CMake 4.5.1 from PyPI into project/toolchain/.venv (needs uv and a Python 3)
#   - OpenCV 4.14.0 source from the GitHub release archive, built with only the modules the script uses
#     (core, imgproc, imgcodecs, highgui, videoio) into project/third_party/opencv-install
# OpenCV's own CMake also downloads two small archives during configure: KleidiCV 26.03 (Arm's image-processing
# kernels, about 0.6 MB) and ADE 0.1.2e (about 0.2 MB). They are cached in opencv-4.14.0/.cache.
set -euo pipefail
cd "$(dirname "$0")"
PY="${PY:-$(command -v python3)}"

if [ ! -x toolchain/.venv/bin/cmake ]; then
  uv venv -q --python "$PY" toolchain/.venv
  uv pip install -q --python toolchain/.venv/bin/python cmake
fi
toolchain/.venv/bin/cmake --version | head -1

mkdir -p third_party/download
cd third_party
[ -f download/opencv-4.14.0.tar.gz ] ||
  curl -sSL -o download/opencv-4.14.0.tar.gz https://github.com/opencv/opencv/archive/refs/tags/4.14.0.tar.gz
[ -d opencv-4.14.0 ] || tar -xzf download/opencv-4.14.0.tar.gz
CM=../toolchain/.venv/bin/cmake
$CM -S opencv-4.14.0 -B opencv-build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PWD/opencv-install" \
  -DBUILD_LIST=core,imgproc,imgcodecs,highgui,videoio -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF \
  -DBUILD_DOCS=OFF -DBUILD_opencv_apps=OFF -DBUILD_JAVA=OFF -DBUILD_opencv_python3=OFF -DBUILD_opencv_python2=OFF \
  -DWITH_FFMPEG=OFF -DWITH_OPENEXR=OFF -DWITH_TIFF=OFF -DWITH_WEBP=OFF -DWITH_OPENJPEG=OFF -DWITH_JASPER=OFF \
  -DWITH_AVIF=OFF -DWITH_IMGCODEC_GIF=OFF -DWITH_PROTOBUF=OFF -DWITH_EIGEN=OFF -DWITH_OPENCL=OFF -DWITH_IPP=OFF \
  -DWITH_ITT=OFF -DWITH_LAPACK=OFF -DWITH_GSTREAMER=OFF -DWITH_1394=OFF -DWITH_VTK=OFF -DWITH_QT=OFF \
  -DBUILD_ZLIB=ON -DBUILD_PNG=ON -DBUILD_JPEG=ON -DOPENCV_GENERATE_PKGCONFIG=ON -DCMAKE_FIND_FRAMEWORK=LAST
$CM --build opencv-build -j 8
$CM --install opencv-build
echo "OpenCV installed to third_party/opencv-install"
