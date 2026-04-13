#!/bin/sh
# Keepalive for devcontainer: run CMD or sleep forever.
# Compatible with devcontainer lifecycle (exec "$@" with our CMD) and direct run.
if [ $# -gt 0 ]; then
    exec "$@"
else
    exec /usr/bin/sleep infinity
fi
