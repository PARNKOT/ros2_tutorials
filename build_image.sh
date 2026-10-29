#!/bin/bash

source variables.sh

DOCKERFILE="Dockerfile@v2"

docker build -t $DOCKER_IMAGE_NAME -f Dockerfile@v2 . 
