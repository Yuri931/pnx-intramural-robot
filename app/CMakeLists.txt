add_library(app INTERFACE)
target_link_libraries(app INTERFACE modules)
target_include_directories(app INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/include")

file(GLOB _app_sources CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp")
target_sources(app INTERFACE ${_app_sources})
