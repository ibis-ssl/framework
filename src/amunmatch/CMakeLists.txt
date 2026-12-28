add_executable(amun-match
    amunmatch.cpp
    matchrunner.cpp
    matchrunner.h
)
target_link_libraries(amun-match
    amun::amun
    amuncli::testtools
    Qt6::Core
    shared::core
    shared::protobuf
)
v8_copy_deps(amun-match)
if (TARGET lib::jemalloc)
    target_link_libraries(amun-match lib::jemalloc)
endif()
