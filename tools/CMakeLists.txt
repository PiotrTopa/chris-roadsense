add_executable(ringdump ringdump.cc)
target_link_libraries(ringdump PRIVATE roadsense_ipc)

# test_linequeue: the JSON line servers (camerad/jsonsock.h, modeld/json_server.h) against a reader that
# falls behind: whole lines dropped (counted), no cut line, the connection kept, `calib` (publish_keep) kept.
# Built with asserts on in every build type (the test's checks are asserts).
add_executable(test_linequeue test_linequeue.cc)
target_include_directories(test_linequeue PRIVATE ${PROJECT_SOURCE_DIR})
target_compile_options(test_linequeue PRIVATE -UNDEBUG)
