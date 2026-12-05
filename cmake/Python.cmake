# Python bindings configuration for VAMP
# This file contains all Python bindings related logic

if(VAMP_BUILD_PYTHON_BINDINGS)
  # Find Python and nanobind dependencies
  find_package(Python 3.8
    REQUIRED COMPONENTS Interpreter Development.Module
    OPTIONAL_COMPONENTS Development.SABIModule)

  CPMAddPackage("gh:wjakob/nanobind#9a25aed8a7edfe60ef9ad1c911e57667bc4916c4")

  # Check if Python is available
  if(NOT Python_FOUND)
    message(FATAL_ERROR "VAMP_BUILD_PYTHON_BINDINGS is ON but Python was not found")
  endif()

  if(NOT VAMP_ROBOT_MODULES)
    list(APPEND VAMP_ROBOT_MODULES
      sphere
      ur5
      panda
      fetch
      baxter
    )

    list(APPEND VAMP_ROBOT_STRUCTS
      Sphere
      UR5
      Panda
      Fetch
      Baxter
    )
  endif()

  foreach(robot ${VAMP_ROBOT_MODULES})
    string(APPEND VAMP_ROBOT_INITS "    vb::init_${robot}(pymodule);\n")
    string(APPEND VAMP_ROBOT_DECLS "    void init_${robot}(nanobind::module_ &pymodule);\n")
    string(APPEND VAMP_ROBOT_QUOTED "\"${robot}\",")
  endforeach()

  list(JOIN VAMP_ROBOT_QUOTED ", " VAMP_ROBOT_NAMES)

  configure_file(
    src/impl/vamp/bindings/python/init.hh.in
    ${CMAKE_CURRENT_BINARY_DIR}/vamp_python_init.hh
    @ONLY
  )

  configure_file(
    src/impl/vamp/bindings/python/python.cc.in
    ${CMAKE_CURRENT_BINARY_DIR}/python.cc
    @ONLY
  )

  list(APPEND VAMP_EXT_SOURCES
    src/impl/vamp/bindings/python/environment.cc
    src/impl/vamp/bindings/python/settings.cc
    ${CMAKE_CURRENT_BINARY_DIR}/python.cc
  )
  foreach(robot_name robot_struct IN ZIP_LISTS VAMP_ROBOT_MODULES VAMP_ROBOT_STRUCTS)
  configure_file(
    src/impl/vamp/bindings/python/robot.cc.in
    ${CMAKE_CURRENT_BINARY_DIR}/${robot_name}.cc
    @ONLY
  )

  list(APPEND VAMP_EXT_SOURCES
    ${CMAKE_CURRENT_BINARY_DIR}/${robot_name}.cc
  )
  endforeach()

  nanobind_add_module(_core_ext
    NB_STATIC
    STABLE_ABI
    NOMINSIZE
    ${VAMP_EXT_SOURCES}
  )

  target_include_directories(_core_ext
    SYSTEM PRIVATE
    ${CMAKE_CURRENT_BINARY_DIR}
  )

  target_link_libraries(_core_ext
    PRIVATE
    vamp_cpp
    Eigen3::Eigen
  )

  # Disable strict warnings for Python bindings to maintain compatibility
  if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    target_compile_options(_core_ext PRIVATE -Wno-c++11-narrowing -Wno-sign-compare)
  endif()

  # --- Python type stubs ---------------------------------------------------
  # _core_ext is a single extension module, but it registers submodules such
  # as vamp._core._core_ext.sphere at import time.  nanobind >= 3.0 can walk
  # them recursively in one stubgen invocation.  Generate the inline stub
  # package next to the sources for normal builds (so Pylance/mypy discover
  # it), and in the build tree for wheel builds:
  #   src/vamp/_core/_core_ext/__init__.pyi
  #   src/vamp/_core/_core_ext/<robot>.pyi
  if(SKBUILD)
    set(VAMP_STUB_ROOT "${CMAKE_BINARY_DIR}/stubs")
  else()
    set(VAMP_STUB_ROOT "${CMAKE_SOURCE_DIR}/src/vamp/_core")
  endif()

  # stubgen has to import the extension as vamp._core._core_ext.  A minimal
  # package root avoids importing the real vamp package (which pulls in numpy
  # and is not guaranteed to be available in the build environment).
  set(VAMP_STUBGEN_ROOT "${CMAKE_BINARY_DIR}/stubgen_root")
  set(VAMP_STUBGEN_STAMP "${VAMP_STUBGEN_ROOT}/.ready")
  add_custom_command(
    OUTPUT "${VAMP_STUBGEN_STAMP}"
    COMMAND ${CMAKE_COMMAND} -E rm -rf "${VAMP_STUBGEN_ROOT}"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${VAMP_STUBGEN_ROOT}/vamp/_core"
    COMMAND ${CMAKE_COMMAND} -E touch "${VAMP_STUBGEN_ROOT}/vamp/__init__.py"
    COMMAND ${CMAKE_COMMAND} -E touch "${VAMP_STUBGEN_ROOT}/vamp/_core/__init__.py"
    COMMAND ${CMAKE_COMMAND} -E create_symlink
            "$<TARGET_FILE:_core_ext>"
            "${VAMP_STUBGEN_ROOT}/vamp/_core/$<TARGET_FILE_NAME:_core_ext>"
    COMMAND ${CMAKE_COMMAND} -E touch "${VAMP_STUBGEN_STAMP}"
    DEPENDS _core_ext "$<TARGET_FILE:_core_ext>"
    COMMENT "Preparing isolated package root for Python stub generation"
    VERBATIM
  )

  # nanobind_add_stub only passes OUTPUT to CMake for dependency tracking
  # when RECURSIVE is set; the actual -O path is VAMP_STUB_ROOT, which makes
  # stubgen create VAMP_STUB_ROOT/_core_ext/{__init__,<robot>}.pyi.
  set(VAMP_STUB_OUTPUTS "${VAMP_STUB_ROOT}/_core_ext/__init__.pyi")
  foreach(robot_name IN LISTS VAMP_ROBOT_MODULES)
    list(APPEND VAMP_STUB_OUTPUTS "${VAMP_STUB_ROOT}/_core_ext/${robot_name}.pyi")
  endforeach()

  nanobind_add_stub(
    vamp_stubs
    MODULE vamp._core._core_ext
    RECURSIVE
    OUTPUT_PATH "${VAMP_STUB_ROOT}"
    OUTPUT ${VAMP_STUB_OUTPUTS}
    PYTHON_PATH "${VAMP_STUBGEN_ROOT}"
    DEPENDS _core_ext "${VAMP_STUBGEN_STAMP}"
    VERBOSE
  )

  install(
    TARGETS _core_ext
    LIBRARY
    DESTINATION vamp/_core
  )

  install(
    DIRECTORY "${VAMP_STUB_ROOT}/_core_ext"
    DESTINATION "vamp/_core"
    OPTIONAL
  )

  if(UNIX AND NOT SKBUILD)
    add_custom_command(TARGET _core_ext POST_BUILD
      COMMAND ${CMAKE_COMMAND} -E rm -f
        "${CMAKE_SOURCE_DIR}/src/vamp/_core/$<TARGET_FILE_NAME:_core_ext>"
      COMMAND ${CMAKE_COMMAND} -E create_symlink
        "$<TARGET_FILE:_core_ext>"
        "${CMAKE_SOURCE_DIR}/src/vamp/_core/$<TARGET_FILE_NAME:_core_ext>"
      VERBATIM
      COMMENT "Symlinking vamp package and _core_ext extension into build tree"
    )
  endif()
endif()
