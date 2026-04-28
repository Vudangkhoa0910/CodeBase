#!/bin/bash
# Setup script to install Docker and NVIDIA Container Toolkit
# Run this script on the host machine (Ubuntu)

set -e

# Colors
GREEN='\033[0;32m'
RED='\033[0;31m'
YELLOW='\033[1;33m'
NC='\033[0m'

echo -e "${GREEN}=========================================="
echo "Docker & NVIDIA Container Toolkit Setup"
echo -e "==========================================${NC}"

# Check if running as root
if [ "$EUID" -eq 0 ]; then
    echo -e "${RED}Please run without sudo. Script will ask for sudo when needed.${NC}"
    exit 1
fi

# 1. Install Docker if not present
echo ""
echo -e "${YELLOW}Step 1: Checking Docker installation...${NC}"

if command -v docker &> /dev/null; then
    echo -e "${GREEN}Docker already installed: $(docker --version)${NC}"
else
    echo "Installing Docker..."
    
    # Remove old versions
    sudo apt-get remove -y docker docker-engine docker.io containerd runc 2>/dev/null || true
    
    # Install prerequisites
    sudo apt-get update
    sudo apt-get install -y \
        ca-certificates \
        curl \
        gnupg \
        lsb-release
    
    # Add Docker's official GPG key
    sudo install -m 0755 -d /etc/apt/keyrings
    curl -fsSL https://download.docker.com/linux/ubuntu/gpg | sudo gpg --dearmor -o /etc/apt/keyrings/docker.gpg
    sudo chmod a+r /etc/apt/keyrings/docker.gpg
    
    # Set up repository
    echo \
      "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.gpg] https://download.docker.com/linux/ubuntu \
      $(. /etc/os-release && echo "$VERSION_CODENAME") stable" | \
      sudo tee /etc/apt/sources.list.d/docker.list > /dev/null
    
    # Install Docker
    sudo apt-get update
    sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
    
    # Add user to docker group
    sudo usermod -aG docker $USER
    
    echo -e "${GREEN}Docker installed successfully${NC}"
fi

# 2. Install NVIDIA Driver if not present
echo ""
echo -e "${YELLOW}Step 2: Checking NVIDIA driver...${NC}"

if command -v nvidia-smi &> /dev/null; then
    echo -e "${GREEN}NVIDIA driver installed:${NC}"
    nvidia-smi --query-gpu=name,driver_version --format=csv,noheader
else
    echo "Installing NVIDIA driver..."
    sudo apt-get update
    sudo apt-get install -y nvidia-driver-535  # Adjust version as needed
    echo -e "${YELLOW}NVIDIA driver installed. Please REBOOT before continuing.${NC}"
    echo "After reboot, run this script again."
    exit 0
fi

# 3. Install NVIDIA Container Toolkit
echo ""
echo -e "${YELLOW}Step 3: Checking NVIDIA Container Toolkit...${NC}"

if dpkg -l | grep -q nvidia-container-toolkit; then
    echo -e "${GREEN}NVIDIA Container Toolkit already installed${NC}"
else
    echo "Installing NVIDIA Container Toolkit..."
    
    # Add the package repositories
    curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
    
    curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
        sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
        sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
    
    sudo apt-get update
    sudo apt-get install -y nvidia-container-toolkit
    
    # Configure Docker to use NVIDIA runtime
    sudo nvidia-ctk runtime configure --runtime=docker
    sudo systemctl restart docker
    
    echo -e "${GREEN}NVIDIA Container Toolkit installed${NC}"
fi

# 4. Verify installation
echo ""
echo -e "${YELLOW}Step 4: Verifying installation...${NC}"

echo "Testing Docker..."
docker run --rm hello-world

echo ""
echo "Testing NVIDIA Docker..."
docker run --rm --gpus all nvidia/cuda:11.8.0-base-ubuntu22.04 nvidia-smi

echo ""
echo -e "${GREEN}=========================================="
echo "Setup completed successfully!"
echo -e "==========================================${NC}"
echo ""
echo "Next steps:"
echo "1. If you were added to docker group, log out and log back in"
echo "2. Navigate to the docker directory:"
echo "   cd $(dirname "$0")"
echo "3. Build the Docker image:"
echo "   ./build_docker.sh"
echo "4. Run the container:"
echo "   ./run_docker.sh"
