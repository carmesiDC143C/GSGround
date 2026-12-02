# 3ds Max plugin (GSGround.dlo). Windows + Visual Studio 2026 (or 2022) + 3ds Max SDK only.

# The SDK installer sets ADSK_3DSMAX_SDK_2027 to the "maxsdk" folder.
set(GSG_MAX_VERSION "2027" CACHE STRING "3ds Max version to build for")
set(MAXSDK "$ENV{ADSK_3DSMAX_SDK_${GSG_MAX_VERSION}}" CACHE PATH "3ds Max SDK folder (the one that contains include/ and lib/)")
set(GSG_MAX_CXX_STANDARD 20 CACHE STRING "C++ standard for the plugin (the 3ds Max 2027 SDK uses C++20)")
set(GSG_MAX_PLUGIN_DIR "" CACHE PATH "Optional: copy GSGround.dlo here after each build (e.g. C:/Program Files/Autodesk/3ds Max 2027/Plugins)")

if(NOT EXISTS "${MAXSDK}/include/max.h" AND EXISTS "${MAXSDK}/maxsdk/include/max.h")
  set(MAXSDK "${MAXSDK}/maxsdk" CACHE PATH "" FORCE)
endif()
if(NOT EXISTS "${MAXSDK}/include/max.h")
  message(FATAL_ERROR
    "3ds Max SDK not found (looked for ${MAXSDK}/include/max.h).\n"
    "Install the 3ds Max ${GSG_MAX_VERSION} SDK, or pass -DMAXSDK=\"C:/Program Files/Autodesk/3ds Max ${GSG_MAX_VERSION} SDK/maxsdk\".")
endif()
message(STATUS "3ds Max SDK: ${MAXSDK}")

add_library(GSGround SHARED gsground.cpp generated/gsground.rc)
set_target_properties(GSGround PROPERTIES
  SUFFIX ".dlo"
  CXX_STANDARD ${GSG_MAX_CXX_STANDARD}
  MSVC_RUNTIME_LIBRARY "MultiThreadedDLL")
target_include_directories(GSGround PRIVATE "${MAXSDK}/include" "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_directories(GSGround PRIVATE "${MAXSDK}/lib/x64/Release")
target_link_libraries(GSGround PRIVATE gsground_core
  core geom gfx mesh maxutil maxscrpt paramblk2 bmm poly comdlg32 comctl32)
target_compile_definitions(GSGround PRIVATE
  UNICODE _UNICODE WIN32 _WINDOWS NOMINMAX _USE_MATH_DEFINES _CRT_SECURE_NO_WARNINGS ISOLATION_AWARE_ENABLED=1)
target_compile_options(GSGround PRIVATE /MP /utf-8 /Zc:wchar_t /GR /EHsc /W3 $<$<NOT:$<CONFIG:Debug>>:/O2> /Zi)
target_link_options(GSGround PRIVATE /DEBUG $<$<NOT:$<CONFIG:Debug>>:/OPT:REF /OPT:ICF>)

# ------------------------------------------------------------------ deploy as an application package
# Every build copies the plug-in into a per-user Autodesk application package, which 3ds Max
# loads at start-up. No admin rights, no plugin.ini edits. Turn off with -DGSG_DEPLOY_PACKAGE=OFF.
set(_gsg_default_bundle "")
if(DEFINED ENV{APPDATA})
  file(TO_CMAKE_PATH "$ENV{APPDATA}/Autodesk/ApplicationPlugins/GSGround.bundle" _gsg_default_bundle)
endif()
option(GSG_DEPLOY_PACKAGE "Copy each build into an Autodesk application package that 3ds Max auto-loads" ON)
set(GSG_PACKAGE_DIR "${_gsg_default_bundle}" CACHE PATH "Application package folder the build deploys to")
if(GSG_DEPLOY_PACKAGE AND GSG_PACKAGE_DIR)
  configure_file("${PROJECT_SOURCE_DIR}/package/PackageContents.xml.in"
                 "${CMAKE_CURRENT_BINARY_DIR}/PackageContents.xml" @ONLY)
  add_custom_command(TARGET GSGround POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "${GSG_PACKAGE_DIR}/Contents"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${CMAKE_CURRENT_BINARY_DIR}/PackageContents.xml" "${GSG_PACKAGE_DIR}/PackageContents.xml"
    COMMAND ${CMAKE_COMMAND} -E copy "$<TARGET_FILE:GSGround>" "${GSG_PACKAGE_DIR}/Contents/"
    COMMENT "Deploying GSGround.dlo to ${GSG_PACKAGE_DIR} (close 3ds Max first: it locks the file)")
  if(MSVC)
    add_custom_command(TARGET GSGround POST_BUILD
      COMMAND ${CMAKE_COMMAND} -E copy "$<TARGET_PDB_FILE:GSGround>" "${GSG_PACKAGE_DIR}/Contents/")
  endif()
  message(STATUS "GS Ground deploys to: ${GSG_PACKAGE_DIR}")
endif()

# ------------------------------------------------------------------ F5 launches 3ds Max
set(_gsg_max_dir "$ENV{ADSK_3DSMAX_x64_${GSG_MAX_VERSION}}")
if(_gsg_max_dir)
  file(TO_CMAKE_PATH "${_gsg_max_dir}" _gsg_max_dir)
  string(REGEX REPLACE "/$" "" _gsg_max_dir "${_gsg_max_dir}")
  set_target_properties(GSGround PROPERTIES
    VS_DEBUGGER_COMMAND "${_gsg_max_dir}/3dsmax.exe"
    VS_DEBUGGER_WORKING_DIRECTORY "${_gsg_max_dir}")
  set_property(DIRECTORY "${PROJECT_SOURCE_DIR}" PROPERTY VS_STARTUP_PROJECT GSGround)
else()
  message(STATUS "ADSK_3DSMAX_x64_${GSG_MAX_VERSION} not set: F5 won't know where 3dsmax.exe is.")
endif()

if(GSG_MAX_PLUGIN_DIR)
  add_custom_command(TARGET GSGround POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy "$<TARGET_FILE:GSGround>" "${GSG_MAX_PLUGIN_DIR}"
    COMMENT "Copying GSGround.dlo to ${GSG_MAX_PLUGIN_DIR}")
endif()
