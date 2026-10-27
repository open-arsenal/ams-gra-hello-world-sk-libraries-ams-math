# All build args — defined once at the top.
# CI overrides BUILDER_PREFIX/BUILDER_TAG to pull cached builder from registry.
ARG BUILD_IMAGE=quay.io/almalinuxorg/almalinux:10.1-20260129
ARG RUNTIME_IMAGE=quay.io/almalinuxorg/10-micro:10.1-20260129
ARG BASE_BUILDER_IMAGE=
ARG BUILDER_PREFIX=
ARG BUILDER_TAG=

# ---- Dependencies / Base Tools ----
FROM ${BUILD_IMAGE} AS deps

RUN dnf install -y epel-release \
    && dnf install -y gcc-c++ make cmake git clang-tools-extra cppcheck boost-devel \
    && dnf clean all

WORKDIR /build

# ---- Builder Base (Resolves to pre-compiled base or compiled deps) ----
FROM ${BASE_BUILDER_IMAGE:-deps} AS builder-base

# ---- Builder ----
FROM builder-base AS builder
WORKDIR /build

COPY . .

RUN make gate

# ---- Builder Cache ----
FROM ${BUILDER_PREFIX}builder${BUILDER_TAG} AS builder-cache

# ---- Runtime ----
FROM ${RUNTIME_IMAGE} AS runtime

COPY --from=builder-cache /build/build/libams_math.a /build/build/libams_math.a
COPY --from=builder-cache /build/build/libams_math.a /usr/local/lib/
COPY --from=builder-cache /build/include/ /usr/local/include/
