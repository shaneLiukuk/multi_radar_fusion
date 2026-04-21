#!/bin/bash
rm -rf build
mkdir -p build
cd build

if [ "$1" = "clean" ];then
    make clean
    rm -rf *
else
    source ~/qnx800/qnx800/qnxsdp-env.sh
    cmake ../ -DCMAKE_TOOLCHAIN_FILE=../cross_compile.cmake
    make -j2
fi

cd ..

