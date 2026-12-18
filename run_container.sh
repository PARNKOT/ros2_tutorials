#!/bin/bash

source variables.sh

docker run -d --name "$DOCKER_CONTAINER_NAME" \
    -v "$GZ_FUEL_CACHE_VOLUME:/root/.gz/fuel" \
    "$DOCKER_IMAGE_NAME" sleep infinity
