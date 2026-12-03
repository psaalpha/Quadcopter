if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    add_executable(crsf_io_test test_crsf_io.c fakes/serial/registers.c)
    target_include_directories(crsf_io_test PRIVATE fakes/serial ../../Master_MCU/BSP
        ../../Master_MCU/Drivers/Communication)
    target_compile_options(crsf_io_test PRIVATE -Wall -Wextra -Werror -pedantic
        -UNDEBUG -Wno-pointer-to-int-cast -fno-pie)
    target_link_options(crsf_io_test PRIVATE -no-pie)
    add_test(NAME crsf_io COMMAND crsf_io_test)
else()
    message(FATAL_ERROR "CRSF register tests require Linux/WSL and GNU or Clang")
endif()
