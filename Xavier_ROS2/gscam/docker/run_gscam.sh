#!/bin/bash
# =============================================================================
# gscam ROS2 Docker Management Script (docker compose)
# Publishes camera image topics for other containers to subscribe
# =============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
COMPOSE_FILE="$SCRIPT_DIR/docker-compose.yml"
DC="docker compose -f $COMPOSE_FILE"

# Colors
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m'

log_info()    { echo -e "${GREEN}[INFO]${NC} $1"; }
log_warn()    { echo -e "${YELLOW}[WARN]${NC} $1"; }
log_error()   { echo -e "${RED}[ERROR]${NC} $1"; }
log_section() { echo -e "\n${BLUE}=== $1 ===${NC}"; }

case "${1:-help}" in
    build)
        log_section "Building gscam Docker Image"
        $DC build
        ;;
    up)
        log_section "Starting gscam front camera"
        $DC up -d
        log_info "Container started. View logs: $0 logs"
        ;;
    down)
        log_section "Stopping gscam"
        $DC down
        ;;
    restart)
        $DC restart
        ;;
    logs)
        $DC logs -f
        ;;
    shell)
        docker exec -it gscam_front bash
        ;;
    status)
        $DC ps
        ;;
    help|*)
        cat <<EOF

gscam ROS2 Docker Management
=============================

Usage: $0 [COMMAND]

Commands:
  build       Build the Docker image
  up          Start container (detached)
  down        Stop and remove container
  restart     Restart container
  logs        Follow container logs
  shell       Open bash in running container
  status      Show container status

Quick Start:
  1. $0 build     # Build image (once, or after code changes)
  2. $0 up        # Start camera
  3. $0 logs      # Watch output
  4. $0 down      # Stop

Published topics:
  /camera_front/camera/image_raw
  /camera_front/camera/image_raw/compressed
  /camera_front/camera/camera_info

EOF
        ;;
esac
