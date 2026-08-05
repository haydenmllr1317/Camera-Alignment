#pragma once

// Centralized run configuration.
// Edit values here, rebuild, and run.
namespace RunConfig
{
    // -------- Calibrate --------
    constexpr int ROI_WIDTH = 96;
    constexpr int ROI_HEIGHT = 100;

    // -------- Steering PID and target move --------
    constexpr double PID_KP_X = 21.5;
    constexpr double PID_KI_X = 0.0;
    constexpr double PID_KD_X = 0.0;

    constexpr double PID_KP_Y = 32.8;
    constexpr double PID_KI_Y = 0.0;
    constexpr double PID_KD_Y = 0.0;

    // Target B = frame center + (MOVE_DELTA_X, MOVE_DELTA_Y)
    constexpr double MOVE_DELTA_X = 1.0;
    constexpr double MOVE_DELTA_Y = 0.0;

    constexpr double SWITCH_DELAY_SECONDS = 1.0;

    // Which axis the loop is allowed to move: "both", "x", or "y".
    constexpr const char* TUNING_AXIS = "x";

    // Which ping-pong leg gets logged: "forward" or "backward".
    constexpr const char* LOG_DIRECTION = "backward";

    // Keep one explicit runtime prompt before entering the closed loop.
    constexpr bool PROMPT_BEFORE_PID_START = true;
}