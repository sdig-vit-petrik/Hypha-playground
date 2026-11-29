# The nodes that are the system's own: the adapter between the Isuzu bags and the localization of the stack, and the initializer
# that starts it.
include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)

add_library(isuzu_adapter_core STATIC src/isuzu_adapter.cpp src/isuzu_initializer.cpp)
target_include_directories(isuzu_adapter_core PUBLIC inc)
target_link_libraries(isuzu_adapter_core PUBLIC hypha::sdk gnss_poser_core)
target_compile_features(isuzu_adapter_core PUBLIC cxx_std_23)
target_compile_options(isuzu_adapter_core PRIVATE -Wall -Wextra -Wpedantic)

foreach(process IN ITEMS autoware_isuzu_adapter autoware_isuzu_initializer)
  hypha_add_node(${process} src/${process}.cpp)
  target_link_libraries(${process} PRIVATE isuzu_adapter_core)
  install(TARGETS ${process} RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
endforeach()
