#!/usr/bin/env bash

set -euo pipefail

if [[ $# -gt 1 || $(uname -s) != Linux ]]; then
    echo 'Usage on Linux with the CUDA toolkit: build-gpu-contractor.sh [output.so]' >&2
    exit 1
fi

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
output=${1:-"$root/build/libosrm_gpu_contractor.so"}
arch=${OSRM_CUDA_ARCH:-86}
if [[ ! $arch =~ ^[0-9]+$ ]]; then
    echo 'OSRM_CUDA_ARCH must be a numeric CUDA compute capability, for example 86.' >&2
    exit 1
fi

flags=(-std=c++17 -O3 -lineinfo --shared --Werror=all-warnings
       -Xcompiler=-fPIC,-Wall,-Wextra,-Werror
       "-gencode=arch=compute_${arch},code=sm_${arch}"
       "-gencode=arch=compute_${arch},code=compute_${arch}")
if [[ -n ${CUDAHOSTCXX:-} ]]; then
    flags+=(-ccbin "$CUDAHOSTCXX")
fi

mkdir -p -- "$(dirname -- "$output")"
"${NVCC:-nvcc}" "${flags[@]}" -I"$root/include" \
    "$root/src/contractor/cuda/gpu_contractor.cu" -o "$output"
