set(PHYSICSMESHTOOL
    main.cpp
)
source_group(apps\\physicsobjecttool FILES ${PHYSICSMESHTOOL})

openmw_add_executable(openmw-physicsobjecttool ${PHYSICSMESHTOOL})

target_link_libraries(openmw-physicsobjecttool
    Boost::program_options
    components
)

if (WIN32)
    target_sources(openmw-physicsobjecttool PRIVATE ${CMAKE_SOURCE_DIR}/files/windows/other-apps.manifest)
endif()

if (BUILD_WITH_CODE_COVERAGE)
    target_compile_options(openmw-physicsobjecttool PRIVATE --coverage)
    target_link_libraries(openmw-physicsobjecttool gcov)
endif()

if (NOT APPLE)
    install(TARGETS openmw-physicsobjecttool ${runtime_dependency_arguments})
endif()

if (MSVC AND PRECOMPILE_HEADERS_WITH_MSVC)
    target_precompile_headers(openmw-physicsobjecttool REUSE_FROM components)
endif()
