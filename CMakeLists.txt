cmake_minimum_required(VERSION 3.10)

# Project Name
    project(SerialInputMapper)

# Set C++ Standard to 11 or higher
    set(CMAKE_CXX_STANDARD 11)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Source files
    set(SOURCE_FILES serial_mapper.cpp)

# Create the executable
    add_executable(serial_mapper ${SOURCE_FILES})

# Links: uinput and serial don't require external .so files, 
# but we add pthread if you decide to use multi-threading later.
    find_package(Threads REQUIRED)
    target_link_libraries(serial_mapper Threads::Threads)

# Optional: Add compiler warnings (helpful for embedded debugging)
    target_compile_options(serial_mapper PRIVATE -Wall -Wextra)

