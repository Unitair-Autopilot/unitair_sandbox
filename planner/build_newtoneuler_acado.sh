#!/usr/bin/env bash

cd $(dirname ${0})
mkdir -p bld

SOURCES="newtoneuler_acado.cpp"
OUTPUTS="-o bld/newtoneuler_acado"

STANDARDS="-std=c++14"
OPTIMIZATIONS="-O3 -ffast-math"
WARNINGS="-Wall -Wextra"

INCLUDE_ACADO="-I /usr/local/include/acado"
LINK_ACADO="-l acado_toolkit_s"

g++ ${SOURCES} ${OUTPUTS} ${STANDARDS} ${OPTIMIZATIONS} ${WARNINGS} ${INCLUDE_ACADO} ${LINK_ACADO}
COMPILE_ERROR=${?}

if [[ ${COMPILE_ERROR} == 0 ]]; then
    if [[ ${1} == "-r" ]]; then
        echo "Running!"
        echo "====="
        ./bld/newtoneuler_acado
        echo "====="
    fi
else
    echo "(will not run)"
fi
