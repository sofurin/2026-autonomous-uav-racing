# Defaults for interactive and login shells in the legacy ROS 2 container.
# Explicit operator settings always win.
if [ -z "${ROS_DOMAIN_ID:-}" ]; then
  export ROS_DOMAIN_ID=0
fi

if [ -z "${RMW_IMPLEMENTATION:-}" ]; then
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
fi
