# The node that is the system's own: the initializer that starts the localization (until Autoware's pose initializer is ported).
include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)

add_library(isuzu_initializer_core STATIC src/isuzu_initializer.cpp)
# inc/ and the header of the services as request and reply topics, which the ports share
target_include_directories(isuzu_initializer_core PUBLIC inc ${CMAKE_CURRENT_SOURCE_DIR}/../../../ports/request_reply/inc)
target_link_libraries(isuzu_initializer_core PUBLIC hypha::sdk)
target_compile_features(isuzu_initializer_core PUBLIC cxx_std_23)
target_compile_options(isuzu_initializer_core PRIVATE -Wall -Wextra -Wpedantic)

hypha_add_node(autoware_isuzu_initializer src/autoware_isuzu_initializer.cpp)
target_link_libraries(autoware_isuzu_initializer PRIVATE isuzu_initializer_core)
install(TARGETS autoware_isuzu_initializer RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
