#!/usr/bin/env bash
# Script for shared dependencies

set -x -o errexit -o pipefail -o nounset

# --no-prime-server: not necessary when no services needed
build_prime_server=true
for arg in "$@"; do
    case "$arg" in
        --no-prime-server) build_prime_server=false ;;
        *) echo "unknown argument: $arg" >&2; exit 1 ;;
    esac
done

# Now, go through and install the build dependencies
sudo apt-get update --assume-yes
env DEBIAN_FRONTEND=noninteractive sudo apt install --yes --quiet \
    autoconf \
    automake \
    ccache \
    clang \
    clang-tidy \
    coreutils \
    curl \
    cmake \
    g++ \
    gcc \
    git \
    jq \
    lcov \
    libboost-all-dev \
    libcurl4-openssl-dev \
    libczmq-dev \
    libgdal-dev \
    libgeos++-dev \
    libgeos-dev \
    libluajit-5.1-dev \
    liblz4-dev \
    libprotobuf-dev \
    libspatialite-dev \
    libsqlite3-dev \
    libsqlite3-mod-spatialite \
    libtool \
    libwebp-dev \
    libzmq3-dev \
    lld \
    locales \
    luajit \
    make \
    osmium-tool \
    parallel \
    pkgconf \
    protobuf-compiler \
    python3-all-dev \
    python3-shapely \
    python3-requests \
    python3-pip \
    spatialite-bin \
    unzip \
    zlib1g-dev

if [ "$build_prime_server" = true ]; then
  # build prime_server from source (pointed at tagged release)
  readonly primeserver_version=0.12.0
  readonly primeserver_dir=/tmp/prime_server
  git clone --branch="$primeserver_version" --recurse-submodules https://github.com/kevinkreiser/prime_server "$primeserver_dir"
  pushd "$primeserver_dir"
  cmake -B build -DCMAKE_BUILD_TYPE=Release -DENABLE_WERROR=OFF
  cmake --build build -j${CONCURRENCY:-$(nproc)}
  sudo cmake --install build
  popd && rm -rf "$primeserver_dir"
fi
