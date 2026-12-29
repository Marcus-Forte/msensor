# The runtime image. 
# To build for arm64 (e.g for Raspberry pi, Nvidia Jetson, ...), simply pass `--platform linux/arm64` to `docker build`.

FROM mdnf1992/cpp-dev AS build

COPY . /src

WORKDIR /src

# Install the Release build and its runtime dependencies into `/app`.
RUN cmake --preset gcc -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX=/app \
    -DBUILD_TESTING=OFF && \
    cmake --build --preset build-gcc --config Release --target install --parallel 6

FROM debian:sid-slim AS runtime

WORKDIR /app

ENV GST_PLUGIN_PATH=/usr/local/lib/aarch64-linux-gnu/gstreamer-1.0:/usr/local/lib/gstreamer-1.0

# libgnutls and the two Boost libraries are what the copied libcamera and libpisp
# need. The Boost version must be the one in the build image.
RUN apt-get update && apt-get install -y \
    libstdc++6 \
    libgstreamer1.0-0 libgstreamer-plugins-base1.0-0 gstreamer1.0-plugins-good libi2c0 libjsoncpp26 \
    libgnutls30t64 libboost-log1.92.0 libboost-thread1.92.0 \
    && rm -rf /var/lib/apt/lists/*

COPY --from=build /app /usr/local/
COPY --from=build /usr/local/share /usr/local/share/
COPY --from=build /usr/local/lib/aarch64-linux-gnu/ /usr/local/lib/aarch64-linux-gnu/
COPY --from=build --chmod=0755 /src/deployment/entrypoint.sh /usr/local/bin/entrypoint.sh

# Fail here, not at run time, if a library the camera needs is missing.
RUN ldconfig && cd /usr/local/lib/aarch64-linux-gnu && \
    libs=$(ldd gstreamer-1.0/libgstlibcamera.so libcamera/ipa/ipa_rpi_*.so) && \
    ! echo "$libs" | grep "not found"

ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD []
# One can use `scratch` as a base and manually call the copied `ld` binary.
# RUN chmod +x /app/lib/ld-linux-aarch64.so.1
# FROM scratch AS runtime
# CMD ["/usr/local/lib/ld-linux-aarch64.so.1", "--library-path=/usr/local/lib", "/usr/local/bin/sensor_publisher"]