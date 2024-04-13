#!/bin/bash

local_dir=$(realpath $(cd $(dirname $0); pwd))
default_build_dir="$local_dir/compile"

if [ ! -d $default_build_dir ];then
    mkdir $default_build_dir
    cd $default_build_dir
    cmake ..
    make -j8
else
    rm -r $default_build_dir
    mkdir $default_build_dir
    cd $default_build_dir
    cmake ..
    make -j8
fi