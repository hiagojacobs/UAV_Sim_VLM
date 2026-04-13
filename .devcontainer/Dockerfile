FROM osrf/ros:humble-desktop-full

# Add vscode user with same UID and GID as your host system
# (Optional, but good practice. We'll use "ros" or "root" for simplicity unless specified, 
# but VS Code often likes a "vscode" user. Let's stick to the default "root" or add one if needed.
# For simplicity with ROS images, sticking to root or standard user is fine, but let's add a sudoer.)

ARG USERNAME=vscode
ARG USER_UID=1000
ARG USER_GID=$USER_UID

# Create the user
RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m $USERNAME \
    #
    # [Optional] Add sudo support. Omit if you don't want to install software after connecting.
    && apt-get update \
    && apt-get install -y sudo \
    && echo "$USERNAME ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME

# Install basic dev tools and dependencies
RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-tk \
    git \
    wget \
    lsb-release \
    gnupg2 \
    curl \
    # PX4/Gazebo dependencies (minimized for container)
    libgstreamer-gl1.0-0 \
    libzbar0 \
    ros-humble-mavros-msgs \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-ros-gz-bridge \
    ros-humble-ros-gz-image \
    && rm -rf /var/lib/apt/lists/*

# Install python dependencies
COPY requirements.txt /tmp/requirements.txt
RUN pip3 install --no-cache-dir -r /tmp/requirements.txt

# Source ROS in bashrc for the user
RUN echo "source /opt/ros/humble/setup.bash" >> /home/$USERNAME/.bashrc

# Devcontainer keepalive: works when CLI injects script (exec "$@" gets our CMD) or when run directly
COPY .devcontainer/devcontainer-entrypoint.sh /usr/local/bin/devcontainer-entrypoint.sh
RUN chmod +x /usr/local/bin/devcontainer-entrypoint.sh

# Set the default user
USER $USERNAME
# No ENTRYPOINT from base (ros_entrypoint.sh) so devcontainer script gets our CMD only
ENTRYPOINT []
CMD ["/usr/bin/sleep", "infinity"]
