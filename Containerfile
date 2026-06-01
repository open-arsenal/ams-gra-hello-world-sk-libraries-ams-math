FROM quay.io/almalinuxorg/almalinux:10.1

RUN dnf install -y epel-release \
    && dnf install -y gcc-c++ make cmake git clang-tools-extra cppcheck boost-devel \
    && dnf clean all

WORKDIR /src
COPY . .

RUN make check
