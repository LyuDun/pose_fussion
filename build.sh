#!/bin/bash

local_dir=$(realpath $(cd $(dirname $0); pwd))
default_build_dir="$local_dir/compile"

if [ -d $default_build_dir ];then
    rm -r $default_build_dir
fi

mkdir $default_build_dir
cd $default_build_dir
cmake ..
make -j8