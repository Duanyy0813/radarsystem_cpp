#!/bin/bash

set -e

APP=RadarSystem
BUILD_DIR=build
DIST_DIR=dist

echo "== Clean old build =="
rm -rf $BUILD_DIR
rm -rf $DIST_DIR

mkdir $BUILD_DIR
mkdir $DIST_DIR

cd $BUILD_DIR

echo "== Configure CMake =="
cmake .. -G "Ninja" \
    -DCMAKE_BUILD_TYPE=Release

echo "== Build =="
cmake --build .

echo "== Copy executable =="
cp ${APP}.exe ../$DIST_DIR/

echo "== Deploy Qt dependencies =="
windeployqt ../$DIST_DIR/${APP}.exe --release --no-translations

echo "== Copy FFTW DLL =="
cp /ucrt64/bin/libfftw3-3.dll ../$DIST_DIR/

echo "== Copy config =="
cp ../config/fastcfar.json ../$DIST_DIR/

echo "== Done. Output: dist/ =="