cmake_minimum_required(VERSION 3.20)
project(scf_fixture C)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
option(DEV_MODE "planted fault 4" ON)
add_executable(rocketchip
    src/main.c
    src/f1_bad.c src/f1_good.c
    src/f2_bad.c src/f2_good.c
    src/f3_bad.c src/f3_good.c
    src/f4_bad.c src/f4_good.c
    src/sub/f5_bad.c src/sub/f5_good.c
    src/f6_bad.c src/f6_good.c
    src/f7_bad_new.c src/f7_good_new.c
    src/f8_user.c
    src/f9_dup.c src/f9_single.c
    src/f10_bad.c src/f10_good.c)
target_include_directories(rocketchip PRIVATE include)
set_target_properties(rocketchip PROPERTIES SUFFIX .elf)
if(DEV_MODE)
    target_compile_definitions(rocketchip PRIVATE DEV_MODE=1)
    target_sources(rocketchip PRIVATE src/f4_devonly.c)
endif()
