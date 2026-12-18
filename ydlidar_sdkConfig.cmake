sudo mkdir -p /usr/local/lib/cmake/ydlidar_sdk
sudo tee /usr/local/lib/cmake/ydlidar_sdk/ydlidar_sdkConfig.cmake > /dev/null << 'EOF'
set(YDLIDAR_SDK_FOUND TRUE)
set(YDLIDAR_SDK_INCLUDE_DIRS "/usr/local/include/src;/usr/local/include/core;/usr/local/include")
set(YDLIDAR_SDK_LIBRARIES "/usr/local/lib/libydlidar_sdk.a;pthread;rt")
if(NOT TARGET ydlidar_sdk)
  add_library(ydlidar_sdk STATIC IMPORTED)
  set_target_properties(ydlidar_sdk PROPERTIES
    IMPORTED_LOCATION "/usr/local/lib/libydlidar_sdk.a"
    INTERFACE_INCLUDE_DIRECTORIES "${YDLIDAR_SDK_INCLUDE_DIRS}"
    INTERFACE_LINK_LIBRARIES "pthread;rt"
  )
endif()
EOF
