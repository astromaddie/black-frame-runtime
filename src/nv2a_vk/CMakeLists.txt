cmake_minimum_required(VERSION 3.20)
project(nv2a_vk C)

# Vulkan 1.3 renderer for the pushbuffer executor (XBOXRECOMP_VULKAN=ON):
# the Switch's NVK from mesa-switch, linked statically (NVK_SDK), or any
# Vulkan driver on Linux. Shares the shader generators with nv2a_gl, in
# their Vulkan dialect, and compiles them with glslang at run time.
add_library(xbox_nv2a_vk STATIC
    nv2a_vk.c
    ../nv2a_gl/gl_vsh.c
    ../nv2a_gl/gl_psh.c
)
target_include_directories(xbox_nv2a_vk PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

find_package(glslang CONFIG REQUIRED)
# glslang::SPIRV holds the C interface's SPIR-V half (glslang_program_SPIRV_*).
target_link_libraries(xbox_nv2a_vk PUBLIC glslang::glslang glslang::SPIRV
    glslang::glslang-default-resource-limits)

if(NINTENDO_SWITCH)
    set(NVK_SDK "" CACHE PATH "mesa-switch install prefix (holds lib/libvulkan.a, include/vulkan)")
    if(NOT EXISTS "${NVK_SDK}/lib/libvulkan.a")
        message(FATAL_ERROR "NVK_SDK must point at a mesa-switch install (no lib/libvulkan.a in '${NVK_SDK}')")
    endif()
    target_include_directories(xbox_nv2a_vk PUBLIC "${NVK_SDK}/include")
    target_sources(xbox_nv2a_vk PRIVATE switch_elf_stubs.c switch_egl_stubs.c)
    # Static NVK and what it needs; listed twice for archive rescanning.
    target_link_libraries(xbox_nv2a_vk PUBLIC
        "${NVK_SDK}/lib/libvulkan.a" expat z nx
        "${NVK_SDK}/lib/libvulkan.a" expat z nx stdc++ m)
else()
    find_package(Vulkan REQUIRED)
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(SDL2 REQUIRED IMPORTED_TARGET sdl2)
    # The distribution glslang is built with its optimizer (static SPIRV-Tools).
    target_link_libraries(xbox_nv2a_vk PUBLIC Vulkan::Vulkan PkgConfig::SDL2
        SPIRV-Tools-opt SPIRV-Tools stdc++)
endif()
# OpenXR on the renderer's own device (nv2a_vk_xr.c; RECOMP_XR=1 at run time,
# off without it): Linux, with the Khronos OpenXR loader.
option(NV2A_VK_XR "Build OpenXR into the Vulkan renderer (Linux)" OFF)
if(NV2A_VK_XR AND NOT NINTENDO_SWITCH)
    find_package(OpenXR CONFIG QUIET)
    set(NV2A_VK_OPENXR_LOADER "" CACHE FILEPATH
        "Optional shared OpenXR loader instead of the package's loader archive")
    if(NOT TARGET OpenXR::openxr_loader)
        # No OpenXR package installed (the Steam Frame has none): use the
        # bundled Khronos headers and a shared loader, by default SteamVR's.
        if(NOT NV2A_VK_OPENXR_LOADER AND EXISTS "/opt/steamvr/bin/linuxarm64/libopenxr_loader.so")
            set(NV2A_VK_OPENXR_LOADER "/opt/steamvr/bin/linuxarm64/libopenxr_loader.so"
                CACHE FILEPATH "Optional shared OpenXR loader" FORCE)
        endif()
        if(NOT NV2A_VK_OPENXR_LOADER)
            message(FATAL_ERROR "No OpenXR CMake package found. Install one, or set "
                "NV2A_VK_OPENXR_LOADER to a libopenxr_loader.so(.1); the headers are bundled.")
        endif()
        add_library(OpenXR::openxr_loader UNKNOWN IMPORTED)
        set_target_properties(OpenXR::openxr_loader PROPERTIES
            IMPORTED_LOCATION "${NV2A_VK_OPENXR_LOADER}"
            INTERFACE_INCLUDE_DIRECTORIES
                "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/openxr-headers/include")
    endif()
    set(_nvkxr_loader OpenXR::openxr_loader)
    if(NV2A_VK_OPENXR_LOADER)
        if(NOT EXISTS "${NV2A_VK_OPENXR_LOADER}")
            message(FATAL_ERROR "OpenXR loader does not exist: ${NV2A_VK_OPENXR_LOADER}")
        endif()
        # Some ARM64 distributions ship only a GCC-LTO loader archive. A
        # packaged shared loader also works with a Clang-built game.
        get_target_property(_nvkxr_includes OpenXR::openxr_loader INTERFACE_INCLUDE_DIRECTORIES)
        target_include_directories(xbox_nv2a_vk PRIVATE ${_nvkxr_includes})
        set(_nvkxr_loader "${NV2A_VK_OPENXR_LOADER}")
    endif()
    target_sources(xbox_nv2a_vk PRIVATE nv2a_vk_xr.c)
    target_compile_definitions(xbox_nv2a_vk PRIVATE NV2A_VK_XR=1)
    # the controllers become the title's first pad (xinput's hooks)
    target_link_libraries(xbox_nv2a_vk PUBLIC ${_nvkxr_loader} xbox_input)
endif()
if(NOT MSVC)
    target_compile_options(xbox_nv2a_vk PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers -O2)
endif()
