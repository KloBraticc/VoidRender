cmake_minimum_required(VERSION 3.16)
project(VoidRender C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_C_VISIBILITY_PRESET hidden)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

if(NOT WIN32)
  find_package(Threads REQUIRED)
endif()

add_library(voidrender SHARED
  src/platform.c
  src/place.c
  src/rbxl.c
  src/mesh.c
  src/terrain.c
  src/raster.c
  src/scene.c
  src/character.c
  src/image.c
  src/lcompile.c src/lvm.c src/llib.c
  third_party/zstd/zstddeclib.c
)
target_include_directories(voidrender PUBLIC include)
target_compile_definitions(voidrender PRIVATE VR_BUILD_DLL)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
  target_compile_options(voidrender PRIVATE "SHELL:-include ${CMAKE_SOURCE_DIR}/src/glibc_compat.h")
endif()
if(NOT WIN32)
  target_link_libraries(voidrender PRIVATE Threads::Threads m)
endif()
if(WIN32)
  set_target_properties(voidrender PROPERTIES PREFIX "")
endif()

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(voidrender PRIVATE -O2 -Wall -Wextra "-ffile-prefix-map=${CMAKE_SOURCE_DIR}=.")
  if(CMAKE_C_COMPILER_ID STREQUAL "GNU")
    target_compile_options(voidrender PRIVATE -fno-ident)
  endif()
  if(MINGW)
    target_link_options(voidrender PRIVATE -static -s)
  elseif(NOT APPLE)
    target_link_options(voidrender PRIVATE -s)
  endif()
elseif(MSVC)
  target_compile_options(voidrender PRIVATE /O2 /W3)
endif()

add_executable(vrtest tools/vrtest.c)
target_link_libraries(vrtest PRIVATE voidrender)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(vrtest PRIVATE -O2 -Wall -Wextra)
  if(MINGW)
    target_link_options(vrtest PRIVATE -static-libgcc -static)
  endif()
endif()
