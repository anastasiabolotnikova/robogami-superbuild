# Robogami projects for mc-rtc-superbuild: clone this repository into mc-rtc-superbuild/extensions/robogami-superbuild.
#
# Descriptions go to the superbuild's catkin data workspace (catkin_data_ws/src, as mc_rtc_data), the robot module to
# robot_modules/ and the controllers to controllers/ in SOURCE_DESTINATION. Everything installs into
# CMAKE_INSTALL_PREFIX with mc_rtc.

# Python packages of the analysis scripts (mc_robogami's workspace scripts, workspace_robogami_controller's scripts),
# installed with apt when missing. Regenerating person_description needs more (see its README); not installed here.
set(ROBOGAMI_PYTHON_APT python3-numpy python3-scipy python3-matplotlib python3-yaml)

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
  DEPENDS mc_robogami person_description
)

AddProject(trajectory_robogami_controller
  GITHUB anastasiabolotnikova/trajectory_robogami_controller
  GIT_TAG origin/main
  SUBFOLDER controllers
  DEPENDS mc_robogami person_description
)

AddProject(workspace_robogami_controller
  GITHUB anastasiabolotnikova/workspace_robogami_controller
  GIT_TAG origin/main
  SUBFOLDER controllers
  DEPENDS mc_robogami person_description
  APT_DEPENDENCIES ${ROBOGAMI_PYTHON_APT}
)

# Installs after workspace_robogami_controller: its GUI shows that controller's installed workspace_shapes.json
AddProject(handover_robogami_controller
  GITHUB anastasiabolotnikova/handover_robogami_controller
  GIT_TAG origin/main
  SUBFOLDER controllers
  DEPENDS mc_robogami person_description workspace_robogami_controller
)
