[hypha DOCS] getting-started.md test snippet needs find_package(GTest), which it does not show
Node:        hello_cycle_step_test; ports/hello_cycle/CMakeLists.txt:12 (find_package(GTest REQUIRED)) and :41 (hypha_add_test)
ROS 1 use:   n/a for hello_cycle
hypha today: docs/getting-started.md, "A test that uses the bus" snippet (lines 53-55) links GTest::gtest_main with no find_package(GTest). lib/cmake/hypha/hyphaConfig.cmake only calls find_dependency(Threads), so the package does not define GTest::gtest_main. examples/scan_cycle/CMakeLists.txt runs find_package(GTest QUIET) before it uses the target; the doc snippet does not.
Impact:      I wrote find_package(GTest REQUIRED) from scan_cycle's CMakeLists.txt, not from this doc. Copied verbatim, the snippet fails at CMake generate, before any compile.
Evidence:    Scratch CMake project outside the repo (the snippet verbatim, plus find_package(hypha CONFIG REQUIRED)), configured with -DCMAKE_PREFIX_PATH=<repo>/.sdk:
             CMake Error at CMakeLists.txt:6 (target_link_libraries):
               Target "my_node_test" links to:
                 GTest::gtest_main
               but the target was not found. ...
             CMake Generate step failed.   (exit 1)
Proposal:    Add find_package(GTest REQUIRED) to the snippet, or have hyphaTesting.cmake find GTest when a test is registered.
