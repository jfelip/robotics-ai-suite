#############################
## Install ROS2 JAZZY
## Updated: 2025-04-02
#############################

echo -e "\e[32m########################\e[0m"
echo -e "\e[32m## Install ROS2 JAZZY\e[0m"
echo -e "\e[32m########################\e[0m"

locale  # check for UTF-8

sudo -E apt-get update && sudo -E apt-get install locales -y
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

locale  # verify settings
sudo -E apt-get install software-properties-common -y
sudo -E add-apt-repository universe
sudo -E apt-get update && sudo -E apt-get install curl -y
sudo -E curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo -E apt-get update
sudo -E apt-get upgrade -y
sudo -E apt-get update
sudo -E apt-get install -y \
    ros-jazzy-desktop \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-control-cmake \
    ros-jazzy-ros2-controllers \
    ros-jazzy-ur \
    ros-jazzy-moveit-setup-assistant \
    ros-jazzy-rmw-cyclonedds-cpp \
    ros-jazzy-rmw-zenoh-cpp \
    ros-jazzy-zenoh-security-tools \
    ros-jazzy-iceoryx-binding-c \
    ros-jazzy-iceoryx-hoofs \
    ros-jazzy-iceoryx-posh \
    ros-jazzy-ffmpeg-image-transport \
    libturbojpeg0-dev \
    ros-dev-tools

# Franka Panda driver support
if apt-cache show ros-jazzy-franka-description >/dev/null 2>&1; then
    sudo -E apt-get install -y ros-jazzy-franka-description
else
    echo -e "\e[33m[ros2] ros-jazzy-franka-description not available; continuing without it.\e[0m"
fi

# Install rosdep
sudo -E apt-get update
sudo -E apt-get install -y python3-rosdep python3-setuptools
# rosdep's Ubuntu entry point still imports pkg_resources, which was removed
# from newer setuptools releases already present in the base image.
sudo -E python3 -m pip install --no-cache-dir --break-system-packages \
    'setuptools==79.0.1'
export PYTHONPATH="/usr/lib/python3/dist-packages${PYTHONPATH:+:${PYTHONPATH}}"
sudo -E env "PYTHONPATH=${PYTHONPATH}" rosdep init
rosdep update

# Display the installed versions
source /opt/ros/jazzy/setup.bash
echo -e "\e[32m########################\e[0m"
echo -e "\e[32m## ROS2 version: `ros2 --version`\e[0m"
echo -e "\e[32m## ROS2 distro: `ros2 doctor` | grep 'ROS Distro'\e[0m"
echo -e "\e[32m########################\e[0m"
