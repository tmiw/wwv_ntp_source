add_executable(wwv wwv.cpp filt.cpp pipewire_input.cpp)

set(Q_FOLDER ${CMAKE_CURRENT_SOURCE_DIR}/../q)
target_include_directories(wwv PRIVATE ${Q_FOLDER}/q_lib/include ${Q_FOLDER}/infra/include)

find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
    pkg_check_modules(PIPEWIRE QUIET IMPORTED_TARGET libpipewire-0.3>=0.3.50)
endif()
if(PIPEWIRE_FOUND)
    target_link_libraries(wwv PRIVATE PkgConfig::PIPEWIRE)
    target_compile_definitions(wwv PRIVATE WWV_HAVE_PIPEWIRE)
endif()
