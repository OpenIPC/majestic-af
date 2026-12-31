# majestic-af — out-of-core autofocus plugin for majestic.
#
# Builds majestic-af.so, a shared object majestic dlopen()s at /usr/lib/. Cross
# compile against the same OpenIPC toolchain majestic uses, e.g.:
#
#   cmake -Bbuild -DCMAKE_TOOLCHAIN_FILE=<majestic>/tools/cmake/toolchains/<cc>.cmake
#   cmake --build build
#
# The HAL seams the plugin calls (sdk_get_focus_value, sdk_set_zoom_mag,
# config_get_*, log_log) are intentionally left UNDEFINED here: they resolve at
# dlopen against the majestic executable, which exports them via its
# cmake/dynamic-list.txt when built WITH_PLUGINS_SUPPORT=ON. So this library does
# not link majestic — it only shares its ABI header.

cmake_minimum_required(VERSION 3.13)
project(majestic-af C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(LIBMOTORS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../motors/motorsd" CACHE PATH
    "Path to the OpenIPC motorsd source tree (optional)")

add_library(majestic-af SHARED
    src/plugin.c
    src/motion.c
    src/proto.c
    src/engine.c
    src/af2.c
    src/af3.c
    src/afsweep.c
    src/frame.c
    src/af_algorithm.c
    src/af_blind_seek.c
    src/actuator.c
    src/schema.c
    src/settings.c
    src/fov.c
    src/act_uart.c
    src/act_ms41908.c
    src/ms41908_calc.c
    src/act_gpiostep.c
    src/gpiostep_calc.c
    src/act_kmotor.c
    src/kmotor_calc.c
    src/act_visca.c
    src/visca_calc.c
    src/act_ms32006.c
    src/ms32006_calc.c)

target_include_directories(majestic-af PRIVATE include)
# fov.c: atan/tan. Part of libc on musl, a library of its own on uClibc and glibc.
target_link_libraries(majestic-af PRIVATE m)

if(EXISTS "${LIBMOTORS_DIR}/src/libmotors.c")
    set(HAVE_ACT_MOTORSD ON)
    set(MOTORSD_JSONC_LIB json-c)
    if(NOT CMAKE_CROSSCOMPILING)
        find_package(PkgConfig QUIET)
        if(PkgConfig_FOUND)
            pkg_check_modules(JSONC QUIET json-c)
        endif()
        if(JSONC_FOUND)
            target_include_directories(majestic-af PRIVATE ${JSONC_INCLUDE_DIRS})
            set(MOTORSD_JSONC_LIB ${JSONC_LIBRARIES})
        elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../json-c/build/libjson-c.a")
            set(LOCAL_JSONC_INC
                "${CMAKE_CURRENT_SOURCE_DIR}/../json-c/include"
                "${CMAKE_CURRENT_SOURCE_DIR}/../json-c/build")
            set(MOTORSD_JSONC_LIB "${CMAKE_CURRENT_SOURCE_DIR}/../json-c/build/libjson-c.a")
            target_include_directories(majestic-af PRIVATE ${LOCAL_JSONC_INC})
        endif()
    endif()
    target_sources(majestic-af PRIVATE
        src/act_motorsd.c
        ${LIBMOTORS_DIR}/src/libmotors.c)
    target_include_directories(majestic-af PRIVATE ${LIBMOTORS_DIR}/include)
    target_compile_definitions(majestic-af PRIVATE HAVE_ACT_MOTORSD=1)
    target_link_libraries(majestic-af PRIVATE ${MOTORSD_JSONC_LIB})
endif()

# Real .so name, not lib*.so — majestic looks for /usr/lib/majestic-af.so.
set_target_properties(majestic-af PROPERTIES
    PREFIX ""
    POSITION_INDEPENDENT_CODE ON)

# FILE_BASENAME is the tag majestic's log macros stamp each line with.
target_compile_definitions(majestic-af PRIVATE FILE_BASENAME="majestic-af")
target_compile_options(majestic-af PRIVATE -Os -Wall -Wextra)

include(GNUInstallDirs)
install(TARGETS majestic-af LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})

# Offline model test — the af2 search's regression guard. It drives src/af2.c
# against a synthetic parfocal lens on a virtual clock, so it runs in
# milliseconds and needs no hardware. Host-native: built only when NOT
# cross-compiling the .so (a cross build has no host runner). Run with `ctest`.
enable_testing()
if(NOT CMAKE_CROSSCOMPILING)
    add_executable(af2_model_test tests/main.c tests/af2_model.c src/af2.c)
    target_include_directories(af2_model_test PRIVATE include tests)
    target_link_libraries(af2_model_test m)
    add_test(NAME af2_model COMMAND af2_model_test)

    # af2's crest levels and rise bar, count by count: static in src/af2.c, so the test
    # includes it whole and stands apart from the model.
    add_executable(af2_levels_test tests/af2_levels.c)
    target_include_directories(af2_levels_test PRIVATE include tests)
    add_test(NAME af2_levels COMMAND af2_levels_test)

    # The af3 step-based bracket-and-return search (the MS41908M / vendor libxmaf method),
    # driven against a synthetic stepper lens with a post-move settle transient and reversal
    # backlash — the two things that defeat a naive search on this hardware. Host-native.
    add_executable(af3_model_test tests/af3_main.c tests/af3_model.c src/af3.c)
    target_include_directories(af3_model_test PRIVATE include tests)
    target_link_libraries(af3_model_test m)
    add_test(NAME af3_model COMMAND af3_model_test)

    # The frame-clocked sweep against a stepper with gear slack and a statistic that lags the lens.
    add_executable(afsweep_model_test tests/afsweep_model.c src/afsweep.c)
    target_include_directories(afsweep_model_test PRIVATE include tests)
    add_test(NAME afsweep_model COMMAND afsweep_model_test)

    # Wire frames. proto.c is pure — no HAL seams, no port — so the bytes this
    # plugin puts on the UART can be checked against the frames the btzoom
    # scripts sent for years, byte for byte. That reference is why deleting
    # those scripts changes nothing on the wire.
    add_executable(proto_test tests/proto_main.c tests/proto_test.c src/proto.c)
    target_include_directories(proto_test PRIVATE include tests)
    add_test(NAME proto COMMAND proto_test)

    # The MS41908M backend's pure logic: verb->axis mapping, the soft-limit clamp,
    # and the zoom->magnification curve. ms41908_calc.c has no SPI / /dev/mem /
    # thread / HAL dependency, so like proto.c it links and runs with nothing stubbed.
    add_executable(actuator_test
        tests/actuator_main.c tests/actuator_test.c src/ms41908_calc.c)
    target_include_directories(actuator_test PRIVATE include tests)
    add_test(NAME actuator COMMAND actuator_test)

    # The gpiostep backend's pure logic: the board config it reads, verb->axis with
    # the board's direction signs, and the clamp that keeps the head off its stops.
    add_executable(gpiostep_test
        tests/gpiostep_main.c tests/gpiostep_test.c tests/config_stub.c src/gpiostep_calc.c
        src/settings.c src/proto.c)
    target_include_directories(gpiostep_test PRIVATE include tests)
    target_compile_definitions(gpiostep_test PRIVATE FILE_BASENAME="gpiostep")
    target_link_libraries(gpiostep_test PRIVATE pthread)
    add_test(NAME gpiostep COMMAND gpiostep_test)

    # The gpiostep backend itself, its stepping thread included: the test includes
    # act_gpiostep.c with its own open() and ioctl() in place of /dev/motorDev.
    add_executable(gpiostep_head_test
        tests/gpiostep_head_test.c tests/config_stub.c
        src/gpiostep_calc.c src/settings.c src/proto.c)
    target_include_directories(gpiostep_head_test PRIVATE include tests src)
    target_compile_definitions(gpiostep_head_test PRIVATE FILE_BASENAME="gpiostep"
        GS_POS_PATH="${CMAKE_CURRENT_BINARY_DIR}/test-gpiostep.pos"
        GS_PRESET_PATH="${CMAKE_CURRENT_BINARY_DIR}/test-gpiostep.presets")
    target_link_libraries(gpiostep_head_test PRIVATE pthread)
    add_test(NAME gpiostep_head COMMAND gpiostep_head_test)

    # The frame a head turns through, from its travel and the lens's field of view.
    add_executable(fov_test tests/fov_test.c src/fov.c)
    target_include_directories(fov_test PRIVATE include tests)
    target_link_libraries(fov_test m)
    add_test(NAME fov COMMAND fov_test)

    # The kmotor backend's pure logic: verb -> the driver's command, the speed
    # scale, and the position arithmetic.
    add_executable(kmotor_test
        tests/kmotor_main.c tests/kmotor_test.c src/kmotor_calc.c src/proto.c)
    target_include_directories(kmotor_test PRIVATE include tests)
    add_test(NAME kmotor COMMAND kmotor_test)

    # The VISCA backend's pure logic: the bytes per verb (as the stock N51813L
    # firmware sends them), the reply parser, and the measured magnification curve.
    add_executable(visca_test
        tests/visca_main.c tests/visca_test.c src/visca_calc.c)
    target_include_directories(visca_test PRIVATE include tests)
    add_test(NAME visca COMMAND visca_test)

    # The MS32006 backend: its pure logic, and the backend itself with its
    # stepping thread against a register-level model of the chip on a clock of
    # its own (tests/ms32006_fake.c), so a move of seconds runs in microseconds.
    add_executable(ms32006_test
        tests/ms32006_main.c tests/ms32006_test.c tests/ms32006_fake.c tests/config_stub.c
        src/act_ms32006.c src/ms32006_calc.c src/settings.c src/proto.c)
    target_include_directories(ms32006_test PRIVATE include tests)
    # The position and preset files go on tmpfs where there is one. The
    # stepping thread fsyncs them, and on a CI runner's disk an fsync outlasts
    # the stillness the tests take for "the head has stopped", so whatever the
    # thread does after the write (the coil pulse after a calibration) landed
    # after the test had already looked. Named after the build directory, so two
    # builds on one machine keep apart.
    set(MS6_STATE_DIR "${CMAKE_CURRENT_BINARY_DIR}")
    if(EXISTS /dev/shm)
        string(MD5 _ms6_tag "${CMAKE_CURRENT_BINARY_DIR}")
        set(MS6_STATE_DIR "/dev/shm/ms32006-${_ms6_tag}")
        file(MAKE_DIRECTORY "${MS6_STATE_DIR}")
    endif()
    target_compile_definitions(ms32006_test PRIVATE FILE_BASENAME="ms32006" MS6_TEST_HOOKS=1
        MS6_POS_PATH="${MS6_STATE_DIR}/test-ms32006.pos"
        MS6_PRESET_PATH="${MS6_STATE_DIR}/test-ms32006.presets")
    target_link_libraries(ms32006_test PRIVATE pthread)
    add_test(NAME ms32006 COMMAND ms32006_test)

    # The MS41908 backend: its board file and the backend itself with its
    # stepping thread, against a register model of the lens chip on a clock of
    # its own (tests/ms41908_fake.c).
    add_executable(ms41908_test
        tests/ms41908_main.c tests/ms41908_test.c tests/ms41908_fake.c tests/config_stub.c
        src/act_ms41908.c src/ms41908_calc.c src/settings.c)
    target_include_directories(ms41908_test PRIVATE include tests)
    target_compile_definitions(ms41908_test PRIVATE FILE_BASENAME="ms41908"
        MS_LENS_STATE="${CMAKE_CURRENT_BINARY_DIR}/test-ms41908.lens")
    target_link_libraries(ms41908_test PRIVATE pthread)
    add_test(NAME ms41908 COMMAND ms41908_test)

    # The settings description the core declares (cmd "schema"). Pure, so it
    # runs with a list of its own, and with the real one from actuator.c
    # against the core's size limit (the backends stubbed by the test).
    add_executable(schema_test
        tests/schema_main.c tests/schema_test.c src/schema.c src/settings.c src/actuator.c)
    target_include_directories(schema_test PRIVATE include tests)
    target_compile_definitions(schema_test PRIVATE FILE_BASENAME="settings")
    target_link_libraries(schema_test PRIVATE pthread)
    if(HAVE_ACT_MOTORSD)
        target_compile_definitions(schema_test PRIVATE HAVE_ACT_MOTORSD=1)
    endif()
    add_test(NAME schema COMMAND schema_test)

    # motion.c's report of motion to the core for a backend that cannot see its
    # motor: the real motion.c and its watchdog thread, a fake actuator, and the
    # engine and core seams stubbed.
    add_executable(motion_report_test tests/motion_report_test.c src/motion.c src/proto.c src/settings.c
        src/fov.c)
    target_include_directories(motion_report_test PRIVATE include tests)
    target_compile_definitions(motion_report_test PRIVATE FILE_BASENAME="motion"
        MOTION_NIGHT_RETRY_MS=50)
    target_link_libraries(motion_report_test PRIVATE pthread m)
    add_test(NAME motion_report COMMAND motion_report_test)

    # plugin.c's command adapter: the answers the core reads, with the engine,
    # motion.c and the settings description stubbed.
    add_executable(plugin_test tests/plugin_test.c src/plugin.c src/proto.c)
    target_include_directories(plugin_test PRIVATE include tests)
    target_compile_definitions(plugin_test PRIVATE FILE_BASENAME="plugin")
    add_test(NAME plugin COMMAND plugin_test)

    # act_uart.c's open against a pseudo-terminal: the line it reports is the
    # one the tty was set to, and a port with no line to set is not opened.
    add_executable(act_uart_test tests/act_uart_test.c src/act_uart.c src/actuator.c src/proto.c src/settings.c)
    target_include_directories(act_uart_test PRIVATE include tests)
    target_compile_definitions(act_uart_test PRIVATE FILE_BASENAME="act_uart"
                               PTZ_GPIO_ROOT="act_uart_gpio")
    if(HAVE_ACT_MOTORSD)
        target_compile_definitions(act_uart_test PRIVATE HAVE_ACT_MOTORSD=1)
    endif()
    target_link_libraries(act_uart_test PRIVATE pthread)
    add_test(NAME act_uart COMMAND act_uart_test)

    if(HAVE_ACT_MOTORSD)
        add_executable(act_motorsd_test
            tests/act_motorsd_test.c src/act_motorsd.c src/proto.c src/settings.c
            ${LIBMOTORS_DIR}/src/libmotors.c)
        target_include_directories(act_motorsd_test PRIVATE
            include tests ${LIBMOTORS_DIR}/include ${LOCAL_JSONC_INC} ${JSONC_INCLUDE_DIRS})
        # A test seam (ACT_MOTORSD_TEST), and a join window with room for a
        # loaded CI runner -- yet under wait_for_op's 400 ms, which a lone
        # count spends the whole window in before it goes out.
        target_compile_definitions(act_motorsd_test PRIVATE FILE_BASENAME="act_motorsd"
                                   ACT_MOTORSD_TEST=1 MD_JOIN_WAIT_MS=100)
        target_link_libraries(act_motorsd_test PRIVATE ${MOTORSD_JSONC_LIB} pthread)
        add_test(NAME act_motorsd COMMAND act_motorsd_test)
    endif()

    # engine.c's state file and its two honesty rules. engine.c imports the core's
    # HAL seams and talks to motion.c, so the test stubs both; the state file and
    # the kernel's boot id are redirected into the build tree the same way the
    # offline model overrides af2's timing constants.
    add_executable(engine_state_test
        tests/engine_main.c tests/engine_state.c src/engine.c src/af2.c src/af3.c src/afsweep.c
        src/af_algorithm.c src/af_blind_seek.c src/proto.c src/settings.c)
    target_include_directories(engine_state_test PRIVATE include tests)
    target_compile_definitions(engine_state_test PRIVATE
        FILE_BASENAME="engine"
        AF_ZOOM_STATE="${CMAKE_CURRENT_BINARY_DIR}/test-af.zoom"
        AF_BOOTID_PATH="${CMAKE_CURRENT_BINARY_DIR}/test-bootid"
        # a whole pass in milliseconds instead of a ~42 s cold seek
        AF_WINDOW_MS=100 AF_BACKLASH_MS=10
        AF_TOTAL_BUDGET_MS=800 AF_SETTLE_MS=2 AF_SAMPLE_MS=2)
    target_link_libraries(engine_state_test m pthread)
    add_test(NAME engine_state COMMAND engine_state_test)

    add_executable(af_blind_seek_test
        tests/af_blind_seek_test.c src/af_algorithm.c src/af_blind_seek.c)
    target_include_directories(af_blind_seek_test PRIVATE include tests)
    target_link_libraries(af_blind_seek_test m)
    add_test(NAME af_blind_seek COMMAND af_blind_seek_test)
endif()
