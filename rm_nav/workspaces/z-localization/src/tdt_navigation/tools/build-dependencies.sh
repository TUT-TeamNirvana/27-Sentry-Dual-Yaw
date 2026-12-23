#!/usr/bin/env bash
set -euo pipefail
third_root="${1:?Usage: build-dependencies.sh /absolute/path/to/rm_nav/third_party}"
[[ "$third_root" = /* ]] || { echo 'Require an absolute dependency directory' >&2; exit 2; }
mkdir -p "$third_root"
third_root="$(cd "$third_root" && pwd)"
checkout() {
  local directory="$1" tag="$2" expected="$3" url="$4"
  if [[ ! -e "$third_root/$directory" ]]; then
    git clone --depth 1 --branch "$tag" "$url" "$third_root/$directory"
  fi
  [[ "$(git -C "$third_root/$directory" rev-parse HEAD)" = "$expected" ]] || {
    echo "Unexpected dependency version: $directory" >&2; exit 2;
  }
  git -C "$third_root/$directory" diff --exit-code HEAD -- . >/dev/null
}
checkout osqp-1.0.0 v1.0.0 236713ce9a56c182ac3230d52108f952afce1523 https://github.com/osqp/osqp.git
checkout qdldl-0.1.8 v0.1.8 138fdac58b9cd1c4137ff1b99152c8108a6cff5b https://github.com/osqp/qdldl.git
checkout osqp-eigen-0.11.0 v0.11.0 b79df5019192550215db28874ec6efa405671918 https://github.com/robotology/osqp-eigen.git
prefix="$third_root/navigation-deps"
cmake -S "$third_root/osqp-1.0.0" -B "$third_root/build-osqp" \
  -DCMAKE_BUILD_TYPE=Release -DOSQP_BUILD_UNITTESTS=OFF -DOSQP_BUILD_DEMO_EXE=OFF \
  -DFETCHCONTENT_SOURCE_DIR_QDLDL="$third_root/qdldl-0.1.8" -DCMAKE_INSTALL_PREFIX="$prefix"
cmake --build "$third_root/build-osqp" --parallel 2
cmake --install "$third_root/build-osqp"
cmake -S "$third_root/osqp-eigen-0.11.0" -B "$third_root/build-osqp-eigen" \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DCMAKE_PREFIX_PATH="$prefix" \
  -DCMAKE_INSTALL_PREFIX="$prefix" '-DCMAKE_INSTALL_RPATH=$ORIGIN' -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON
cmake --build "$third_root/build-osqp-eigen" --parallel 2
cmake --install "$third_root/build-osqp-eigen"
