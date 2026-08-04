cmake_minimum_required(VERSION 3.15)
project(Camera-Alignment)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(Camera-Alignment
    src/main.cpp
    src/calibrate.cpp
    src/dark_frame.cpp
    src/steering.cpp
    src/utils.cpp
    src/reliability_check.cpp
)

add_executable(SettleLogSummary
    src/summarize_settle_logs.cpp
)

target_include_directories(Camera-Alignment PRIVATE
    "C:/Users/yb2/Desktop/Vimba_4.2/Vimba_4.2"
)

target_link_libraries(Camera-Alignment PRIVATE
    "C:/Users/yb2/Desktop/Vimba_4.2/Vimba_4.2/VimbaCPP/Lib/Win64/VimbaCPP.lib"
)

add_custom_command(TARGET Camera-Alignment POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "C:/Users/yb2/Desktop/Vimba_4.2/Vimba_4.2/VimbaCPP/Bin/Win64/VimbaC.dll"
        "C:/Users/yb2/Desktop/Vimba_4.2/Vimba_4.2/VimbaCPP/Bin/Win64/VimbaCPP.dll"
        "C:/Users/yb2/Desktop/Vimba_4.2/Vimba_4.2/VimbaCPP/Bin/Win64/VimbaCPPd.dll"
        "C:/Program Files/Newport/Newport USB Driver/Bin/usbdll.dll"
    $<TARGET_FILE_DIR:Camera-Alignment>

)