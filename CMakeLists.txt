# Robogami projects for mc-rtc-superbuild: clone this repository into mc-rtc-superbuild/extensions/robogami-superbuild.
#
# Descriptions go to the superbuild's catkin data workspace (catkin_data_ws/src, as mc_rtc_data), the robot module to
# robot_modules/ and the controllers to controllers/ in SOURCE_DESTINATION. Everything installs into
# CMAKE_INSTALL_PREFIX with mc_rtc.

# Python packages of the analysis scripts (mc_robogami's workspace scripts, workspace_robogami_controller's scripts)
# and of robogami_description's URDF generator (python3-stl), installed with apt when missing. Regenerating
# person_description needs more (see its README); not installed here.
set(ROBOGAMI_PYTHON_APT python3-numpy python3-scipy python3-matplotlib python3-yaml python3-stl)

# robogami_description's show_urdf.py launch file (RViz sliders); ROS_DISTRO as the superbuild installs ROS with it
if(WITH_ROS_SUPPORT AND ROS_DISTRO)
  list(APPEND ROBOGAMI_PYTHON_APT ros-${ROS_DISTRO}-joint-state-publisher-gui)
endif()

if(WITH_ROS_SUPPORT)
  set(ROBOGAMI_DESCRIPTION_ARGS WORKSPACE data_ws)
else()
  set(ROBOGAMI_DESCRIPTION_ARGS CMAKE_ARGS -DDISABLE_ROS=ON)
endif()

# Descriptions
AddCatkinProject(robogami_description
  GITHUB anastasiabolotnikova/robogami_description
  GIT_TAG origin/main
  ${ROBOGAMI_DESCRIPTION_ARGS}
)

AddCatkinProject(person_description
  GITHUB anastasiabolotnikova/person_description
  GIT_TAG origin/main
  ${ROBOGAMI_DESCRIPTION_ARGS}
)

# Robot module, precomputed arm workspaces and the mc_robogami CMake package (headers for controllers)
AddProject(mc_robogami
  GITHUB anastasiabolotnikova/mc_robogami
  GIT_TAG origin/main
  SUBFOLDER robot_modules
  DEPENDS mc_rtc robogami_description
  APT_DEPENDENCIES ${ROBOGAMI_PYTHON_APT}
)

# Robot module for person_description's people (person_male, person_female_torso, ...)
AddProject(mc_person
  GITHUB anastasiabolotnikova/mc_person
  GIT_TAG origin/main
  SUBFOLDER robot_modules
  DEPENDS mc_rtc person_description
)

# Controllers
AddProject(robogami_controller
  GITHUB anastasiabolotnikova/robogami_controller
  GIT_TAG origin/main
  SUBFOLDER controllers
  DEPENDS mc_robogami
)

AddProject(mm_robogami_controller
  GITHUB anastasiabolotnikova/multi_module_robogami_controller
  GIT_TAG origin/main
  SUBFOLDER controllers
  DEPENDS mc_robogami
)

AddProject(pbvs_robogami_controller
  GITHUB anastasiabolotnikova/pbvs_robogami_controller
  GIT_TAG origin/main
  SUBFOLDER controllers
  DEPENDS mc_robogami mc_person
)

AddProject(trajectory_robogami_controller
  GITHUB anastasiabolotnikova/trajectory_robogami_controller
  GIT_TAG origin/main
  SUBFOLDER controllers
  DEPENDS mc_robogami mc_person
)

AddProject(workspace_robogami_controller
  GITHUB anastasiabolotnikova/workspace_robogami_controller
  GIT_TAG origin/main
  SUBFOLDER controllers
  DEPENDS mc_robogami mc_person
  APT_DEPENDENCIES ${ROBOGAMI_PYTHON_APT}
)

AddProject(handover_robogami_controller
  GITHUB anastasiabolotnikova/handover_robogami_controller
  GIT_TAG origin/main
  SUBFOLDER controllers
  DEPENDS mc_robogami mc_person
)

# cmake --build --preset relwithdebinfo --target update-robogami: pull all the projects above (not mc_rtc)
add_custom_target(update-robogami)
add_dependencies(update-robogami update-robogami_description update-person_description update-mc_robogami
  update-mc_person update-robogami_controller update-mm_robogami_controller update-pbvs_robogami_controller
  update-trajectory_robogami_controller update-workspace_robogami_controller update-handover_robogami_controller)
