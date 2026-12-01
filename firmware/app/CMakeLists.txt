cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(hockey_sensor)

target_compile_definitions(app PRIVATE
  HKS_HIGHG_DNP=1
)

target_include_directories(app PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../include
)

target_sources(app PRIVATE
  src/main.c
  ../src/hks_crc32.c
  ../src/hks_sha256.c
  ../src/hks_contract.c
  ../src/hks_flash_log.c
  ../src/hks_protocol.c
  ../src/hks_attitude.c
  ../hal/hal_nrf5340_zephyr.c
)
