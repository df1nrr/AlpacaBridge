cmake_minimum_required(VERSION 3.20)

# PrimaLuceLab SESTO SENSO 3 / ESATTO / SESTO SENSO 2 focusers: a JSON protocol over the
# focuser's USB CDC port (115200 8N1), from INDI's primalucacommandset. No vendor SDK.
set(PRIMALUCELAB_SOURCES
    primalucelab_focuser_protocol_wrapper.cpp
    primalucelab_focuser_driver.cpp
    primalucelab_catalog.cpp
)

add_library(alpacacore_primalucelab STATIC ${PRIMALUCELAB_SOURCES})

target_include_directories(alpacacore_primalucelab PRIVATE
    ${CMAKE_SOURCE_DIR}/include
)

find_package(Threads REQUIRED)
target_link_libraries(alpacacore_primalucelab PRIVATE Threads::Threads)

# Links down to alpacacore, never the reverse (open-astro#710).
target_link_libraries(alpacacore_primalucelab PRIVATE alpacacore)
