#! /bin/bash
# Build Debian packages of px4_msgs and the library for one ROS distribution.
# Run it in a ROS container, the packages end up in packages/:
#
#   docker run --rm -v "$PWD":/src -w /src ros:jazzy-ros-base scripts/build-debian-packages.sh
#
# With --check-dependencies it removes all ROS packages of the container first and builds
# with only the dependencies that package.xml names, like the ROS build farm. Not for a
# release, these packages may only run with the newest ROS packages.
#
# Environment:
#   VERSION   version of the packages (default: the one in package.xml)
#   PX4_MSGS  release of px4_msgs to build with, together with VERSION
#   PX4_MSGS_COMMIT  commit tested for that release (default: its tag)
set -eo pipefail

if [ "$1" = --check-dependencies ]; then
  if [ ! -e /.dockerenv ] && [ ! -e /run/.containerenv ]; then
    echo "$1 removes all ROS packages, so it only runs in a container" >&2
    exit 1
  fi
  apt-get purge -y "ros-$ROS_DISTRO-*"
  apt-get autoremove --purge -y
fi

out_dir="$PWD/packages"
build_dir="$(mktemp -d)"
mkdir -p "$out_dir"

apt-get update
apt-get install -y --no-install-recommends python3-bloom debhelper dh-python fakeroot

vcs import "$build_dir" < dependencies.repos
cp -r px4_ros2_cpp px4_ros2_py "$build_dir"
if [ -n "$VERSION" ]; then
  git -C "$build_dir/px4_msgs" checkout --detach "${PX4_MSGS_COMMIT:-v$PX4_MSGS}"
  # The library only runs with the messages it was built with, and without a range apt installs any px4_msgs
  minor="${VERSION%.*}"
  next="${minor%.*}.$((${minor#*.} + 1)).0"
  sed -i -e "s|<version>.*</version>|<version>$VERSION</version>|" \
    -e "s|<depend>px4_msgs<|<depend version_gte=\"$PX4_MSGS\" version_lt=\"$next\">px4_msgs<|" \
    -e "s|<depend>px4_ros2_cpp<|<depend version_gte=\"$VERSION\" version_lt=\"$next\">px4_ros2_cpp<|" \
    "$build_dir"/px4_ros2_*/package.xml
fi

# rosdep does not know the packages that are only built here
for package in px4_msgs px4_ros2_cpp; do
  echo "$package: {ubuntu: [ros-$ROS_DISTRO-${package//_/-}]}"
done > /tmp/rosdep.yaml
echo "yaml file:///tmp/rosdep.yaml" > /etc/ros/rosdep/sources.list.d/10-px4.list
# The download of the lists fails now and then
rosdep update || (sleep 30; rosdep update) || (sleep 60; rosdep update)

for package in px4_msgs px4_ros2_cpp px4_ros2_py; do
  cd "$build_dir/$package"
  rosdep install --from-paths . -y
  bloom-generate rosdebian
  env -u ROS_DISTRO DEB_BUILD_OPTIONS=nocheck fakeroot debian/rules binary
  apt-get install -y "$build_dir"/ros-*.deb # the next package needs it
  mv "$build_dir"/ros-*.deb "$out_dir"
done
