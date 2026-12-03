cmake_minimum_required(VERSION 3.16)
project(hmc_turn_policy VERSION 1.0.0 LANGUAGES CXX)

include(CTest)
include(GNUInstallDirs)

add_library(hmc_turn_policy SHARED src/turn_policy.cpp)
target_compile_features(hmc_turn_policy PUBLIC cxx_std_17)
target_compile_definitions(hmc_turn_policy PRIVATE HMC_TURN_POLICY_BUILD)
target_include_directories(hmc_turn_policy PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
set_target_properties(hmc_turn_policy PROPERTIES
    CXX_EXTENSIONS OFF
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN YES)

if(BUILD_TESTING)
    add_executable(hmc_turn_policy_test tests/turn_policy_test.cpp)
    target_link_libraries(hmc_turn_policy_test PRIVATE hmc_turn_policy)
    add_test(NAME hmc_turn_policy COMMAND hmc_turn_policy_test)
endif()

install(TARGETS hmc_turn_policy
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(FILES include/hmc_turn_policy.h DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
