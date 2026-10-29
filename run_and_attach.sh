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
    -v $SCRIPT_DIR:/workspace \
    ${DOCKER_IMAGE_NAME} bash

    #-e __NV_PRIME_RENDER_OFFLOAD=1 \
    #-e __GLX_VENDOR_LIBRARY_NAME=nvidia \


#docker run -it --rm \
#    --gpus all \
#    --net=host \
#    --ipc=host \
#    -e DISPLAY=$DISPLAY \
#    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
#    -e XAUTHORITY=$XAUTHORITY \
#    -v $XAUTHORITY:$XAUTHORITY:rw \
#    --device /dev/dri \
#    ${DOCKER_IMAGE_NAME} bash

