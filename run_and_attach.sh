xhost +local:docker

source variables.sh

SCRIPT_DIR=`dirname $(realpath $0)`
echo "script dir: $SCRIPT_DIR"

docker run -it \
    --gpus=all \
    --net=host \
    --ipc=host \
    -e DISPLAY=$DISPLAY \
    -e NVIDIA_DRIVER_CAPABILITIES=all \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    --device=/dev/dri \
    -v "$GZ_FUEL_CACHE_VOLUME:/root/.gz/fuel" \
    -v $SCRIPT_DIR:/workspace \
    ${DOCKER_IMAGE_NAME} bash


