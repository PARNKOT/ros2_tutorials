#!/bin/bash

source variables.sh

docker run -d --name $DOCKER_CONTAINER_NAME $DOCKER_IMAGE_NAME sleep infinity
