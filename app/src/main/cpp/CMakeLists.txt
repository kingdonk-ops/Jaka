cmake_minimum_required(VERSION 3.22.1)
project(questjaka C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenXR REQUIRED CONFIG)  # from the openxr_loader_for_android AAR (prefab)

add_library(native_app_glue STATIC ${ANDROID_NDK}/sources/android/native_app_glue/android_native_app_glue.c)
target_include_directories(native_app_glue PUBLIC ${ANDROID_NDK}/sources/android/native_app_glue)

add_library(questjaka SHARED app/main.cpp core/robot.cpp)
target_include_directories(questjaka PRIVATE core app)
target_compile_options(questjaka PRIVATE -Wall -Wno-missing-field-initializers)
# keep the NativeActivity entry point from being stripped
set_property(TARGET questjaka APPEND_STRING PROPERTY LINK_FLAGS " -u ANativeActivity_onCreate")
target_link_libraries(questjaka native_app_glue OpenXR::openxr_loader android EGL GLESv3 log)
