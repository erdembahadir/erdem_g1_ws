Binaries the Orin image build needs (build containers on the Orin cannot reach github.com:443). `*.zip` here is gitignored; `scripts/deploy_orin.sh` sends it.
Fetch on the laptop, from the workspace root:

    curl -fL -o docker/vendor/zenoh-plugin-ros2dds-1.10.2-aarch64.zip https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/releases/download/1.10.2/zenoh-plugin-ros2dds-1.10.2-aarch64-unknown-linux-gnu-standalone.zip
    echo "af4ee9ee4b442a88dcff9051c56ff853025efbaf6ffb8405f7bc24a761b7b9da  docker/vendor/zenoh-plugin-ros2dds-1.10.2-aarch64.zip" | sha256sum -c
