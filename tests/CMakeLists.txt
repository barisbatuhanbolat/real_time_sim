# Test executable
add_executable(test_simulator
    test_simulator.cpp
)

target_link_libraries(test_simulator
    PRIVATE rtos_sim_frontend rtos_sim_core rtos_sim_rtos rtos_sim_bsps
)

if(ARCH_AARCH64)
    target_link_libraries(test_simulator PRIVATE rtos_sim_arch_aarch64)
endif()
if(ARCH_PPC32)
    target_link_libraries(test_simulator PRIVATE rtos_sim_arch_ppc32)
endif()
if(ARCH_PPC64)
    target_link_libraries(test_simulator PRIVATE rtos_sim_arch_ppc64)
endif()
if(ARCH_X86_64)
    target_link_libraries(test_simulator PRIVATE rtos_sim_arch_x86_64)
endif()

# Add test
add_test(NAME simulator_test COMMAND test_simulator)

# Enable C++20 for test
target_compile_features(test_simulator PRIVATE cxx_std_20)