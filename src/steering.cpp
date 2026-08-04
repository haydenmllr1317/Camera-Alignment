#define NOMINMAX
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <chrono>
#include <thread>
#include <filesystem>
#include <limits>
#include <conio.h>    // _kbhit(), _getch() -- Windows only
#include <windows.h>  // serial port I/O for the Picomotor -- Windows only
#include <VimbaCPP/Include/VimbaCPP.h>
#include "steering.h"
#include "runtime_config.h"
#include "utils.h"
#include <mutex>

using namespace AVT::VmbAPI;
namespace fs = std::filesystem;

const int MAX_ITERATIONS = 10000; // safety backstop

// ---------------------------------------------------------------------
// Output folder layout
// ---------------------------------------------------------------------
const std::string FRAMES_DIR = "output/frames";
const std::string LOGS_DIR   = "output/logs";

// ---------------------------------------------------------------------
// Tunable constants -- these are now only used as the *defaults* shown
// to the user when prompting for PID gains / target positions. The
// values actually used by the control loop are read from stdin in
// main() (see promptForDouble / the PID + target setup block).
// ---------------------------------------------------------------------
const double PIXEL_TOLERANCE      = 1.0;    // px; below this, don't bother moving (deadband)
const long   MAX_STEPS_PER_MOVE   = 5000;   // clamp so a bad fit/integral spike can't slam the stage
const int    MOTION_TIMEOUT_MS    = 15000;  // how long to wait for a move to finish before giving up
const char*  CALIBRATION_MATRIX_FILE = "steering_calibration_matrix.txt";
const long   DEFAULT_CALIBRATION_STEPS_AXIS1 = 200;
const long   DEFAULT_CALIBRATION_STEPS_AXIS2 = 200;
const int    CALIBRATION_SETTLE_MS = 300;
const double MIN_CALIBRATION_PIXEL_SHIFT = 0.5;
const double MIN_CALIBRATION_DETERMINANT = 1e-9;

// Default PID gains operate on pixel error -> desired pixel correction.
// That correction is converted to motor steps through the inverse of the
// measured calibration matrix below.
const double DEFAULT_PID_KPX = 1.05;
const double DEFAULT_PID_KIX = 0.0;
const double DEFAULT_PID_KDX = 0.0;
const double DEFAULT_PID_KPY = 1.0;
const double DEFAULT_PID_KIY = 0.0;
const double DEFAULT_PID_KDY = 0.0;
const double PID_INTEGRAL_LIMIT = 200.0; // pixel-seconds, anti-windup clamp
const double DEFAULT_SWITCH_DELAY_SECONDS = 1.0; // how long to pause once the beam has settled at a target, before switching to the other target. Shown as a default in the prompt below.

// How many consecutive in-tolerance iterations count as "settled"
const int SETTLE_ITERATIONS_REQUIRED = 1;

// --- Possible-clipping detection thresholds ---
// A clean, single-mode Gaussian beam should have its center-of-mass (COM,
// computed over the whole frame) agree closely with the Gaussian-fit
// center (computed from one row/column slice, symmetric-profile
// assumption). If something upstream clips/distorts the beam, these two
// estimates can pull apart -- see conversation for why.
const double COM_CENTER_DIVERGENCE_THRESHOLD = 8.0; // px

void ensureDirectories()
{
    std::error_code ec;
    fs::remove_all(FRAMES_DIR, ec);
    if (ec)
    {
        std::cout << "Warning: could not clear " << FRAMES_DIR << ": " << ec.message() << "\n";
        ec.clear();
    }

    fs::create_directories(FRAMES_DIR, ec);
    if (ec)
    {
        std::cout << "Warning: could not create " << FRAMES_DIR << ": " << ec.message() << "\n";
        ec.clear();
    }

    fs::create_directories(LOGS_DIR);
}

static VmbInt64_t clampToFeatureRange(FeaturePtr feature, VmbInt64_t requested)
{
    VmbInt64_t minVal = 0, maxVal = 0, stepVal = 1;
    feature->GetRange(minVal, maxVal);
    feature->GetIncrement(stepVal);
    if (stepVal <= 0) stepVal = 1;

    VmbInt64_t clamped = std::max(minVal, std::min(maxVal, requested));
    VmbInt64_t steps = (clamped - minVal) / stepVal;
    clamped = minVal + steps * stepVal;
    return clamped;
}

const int NUM_ACQUISITION_BUFFERS = 5; // small pipeline; raise if you see frequent getLatestFrame timeouts
 
 
class ContinuousFrameObserver : virtual public IFrameObserver
{
public:
    ContinuousFrameObserver(CameraPtr pCamera, FrameBuffer* pBuffer)
    : IFrameObserver(pCamera), m_pBuffer(pBuffer) {}
 
    // Called by Vimba on its own internal thread whenever a queued frame
    // buffer is filled. Keep this fast: copy out, notify, re-queue.
    void FrameReceived(const FramePtr pFrame)
    {
        VmbFrameStatusType status;
        VmbErrorType err = pFrame->GetReceiveStatus(status);
    
        if (err == VmbErrorSuccess && status == VmbFrameStatusComplete)
        {
            VmbPixelFormatType pixelFormat;
            pFrame->GetPixelFormat(pixelFormat);
            
            if (pixelFormat == VmbPixelFormatMono8)
            {
            VmbUint32_t width = 0, height = 0;
            VmbUchar_t* pImage = nullptr;
            pFrame->GetWidth(width);
            pFrame->GetHeight(height);
            pFrame->GetImage(pImage);
            
            size_t totalPixels = (size_t)width * (size_t)height;
            
            std::lock_guard<std::mutex> lock(m_pBuffer->mutex);
            m_pBuffer->width = width;
            m_pBuffer->height = height;
            m_pBuffer->data.assign(pImage, pImage + totalPixels);
            m_pBuffer->hasNewFrame = true;
            m_pBuffer->cv.notify_one();
            }
            // else: unexpected format, silently drop this frame
        }
    
        // Whether or not we used it, this buffer MUST go back into the
        // queue immediately or the camera stalls once all announced
        // buffers are used up (m_pCamera is a protected member supplied
        // by IFrameObserver's constructor).
        m_pCamera->QueueFrame(pFrame);
    }
    
private:
    FrameBuffer* m_pBuffer;
};


class PicomotorController
{
    typedef long (__stdcall *OpenDevicesFunc)(int, bool, int*);
    typedef void (__stdcall *UninitSystemFunc)(void);
    typedef long (__stdcall *SendAsciiFunc)(long, char*, unsigned long);
    typedef long (__stdcall *GetAsciiFunc)(long, char*, unsigned long, unsigned long*);

public:
    ~PicomotorController() { disconnect(); }

    bool connect(int deviceAddress, const std::string& dllPath = "UsbDll.dll")
    {
        address = deviceAddress;

        hDll = LoadLibraryA(dllPath.c_str());
        if (!hDll)
        {
            std::cout << "Could not load " << dllPath << " (check it's next to the .exe, "
                         "and that its bitness -- 32/64-bit -- matches this build).\n";
            return false;
        }

        openDevices  = (OpenDevicesFunc)GetProcAddress(hDll, "newp_usb_open_devices");
        uninitSystem = (UninitSystemFunc)GetProcAddress(hDll, "newp_usb_uninit_system");
        sendAscii    = (SendAsciiFunc)GetProcAddress(hDll, "newp_usb_send_ascii");
        getAscii     = (GetAsciiFunc)GetProcAddress(hDll, "newp_usb_get_ascii");

        if (!openDevices || !uninitSystem || !sendAscii || !getAscii)
        {
            std::cout << "UsbDll.dll loaded but expected functions were not found "
                         "(wrong/old DLL version?).\n";
            disconnect();
            return false;
        }

        int numDevices = 0;
        long err = openDevices(0, true, &numDevices); // 0 = any product ID, address = USB address
        if (err != 0 || numDevices == 0)
        {
            std::cout << "newp_usb_open_devices failed (err=" << err
                      << ", devices found=" << numDevices << ")\n";
            disconnect();
            return false;
        }

        std::cout << "Opened " << numDevices << " Picomotor device(s) on the USB bus.\n";
        return true;
    }

    void disconnect()
    {
        if (uninitSystem) uninitSystem();
        if (hDll) { FreeLibrary(hDll); hDll = nullptr; }
        openDevices = nullptr; uninitSystem = nullptr;
        sendAscii = nullptr; getAscii = nullptr;
    }

    bool sendRaw(const std::string& cmd)
    {
        // newp_usb_send_ascii appends a carriage return itself if missing.
        long err = sendAscii(address, const_cast<char*>(cmd.c_str()), (unsigned long)cmd.size());
        return err == 0;
    }

    // Sends a command and reads back the response (used for '?' queries).
    std::string query(const std::string& cmd)
    {
        if (!sendRaw(cmd)) return "";
        std::this_thread::sleep_for(std::chrono::milliseconds(20)); // let the controller respond
        char buf[256] = { 0 };
        unsigned long bytesRead = 0;
        long err = getAscii(address, buf, sizeof(buf) - 1, &bytesRead);
        if (err != 0) return "";
        std::string response(buf, bytesRead);
        while (!response.empty() && (response.back() == '\r' || response.back() == '\n'))
            response.pop_back();
        return response;
    }

    bool relativeMove(int axis, long steps)
    {
        if (steps == 0) return true;
        std::string cmd = std::to_string(axis) + "PR" + std::to_string(steps);
        return sendRaw(cmd);
    }

    // Polls until the given axis reports motion done, or timeoutMs elapses.
    bool waitForMotionDone(int axis, int timeoutMs)
    {
        auto start = std::chrono::steady_clock::now();
        while (true)
        {
            std::string resp = query(std::to_string(axis) + "MD?");
            // NOTE: verify against your firmware -- see class comment above.
            if (!resp.empty())
            {
                if (resp.back() == '1') return true; // motion done
                if (resp.back() == '0') { std::cout << "Axis " << axis << " still moving...\n"; }
                else { std::cout << "Unexpected response to MD? query: '" << resp << "'\n"; }
            }
            double elapsed = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - start).count();
            if (elapsed > timeoutMs)
            {
                std::cout << "Timeout waiting for axis " << axis << " to finish moving\n";
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }

    long getPosition(int axis)
    {
        std::string resp = query(std::to_string(axis) + "TP?");
        try { return std::stol(resp); } catch (...) { return 0; }
    }

    void stopAll() { sendRaw("AB"); }

private:
    HMODULE hDll = nullptr;
    int address = 1;
    OpenDevicesFunc  openDevices  = nullptr;
    UninitSystemFunc uninitSystem = nullptr;
    SendAsciiFunc    sendAscii    = nullptr;
    GetAsciiFunc     getAscii     = nullptr;
};

// =======================================================================
// ---- PID controller (one instance per axis, operating in pixel     ----
// ---- error space). The output is a desired beam correction in       ----
// ---- pixels, which we convert to motor steps using the inverse      ----
// ---- calibration matrix measured below.                             ----
// =======================================================================
struct PIDController
{
    double kp, ki, kd;
    double integral = 0.0;
    double prevError = 0.0;
    bool hasPrev = false;
    double integralLimit;

    PIDController(double p, double i, double d, double iLimit)
        : kp(p), ki(i), kd(d), integralLimit(iLimit) {}

    double compute(double error, double dt)
    {
        integral += error * dt;
        if (integral >  integralLimit) integral =  integralLimit;
        if (integral < -integralLimit) integral = -integralLimit;

        double derivative = 0.0;
        if (hasPrev && dt > 1e-6) derivative = (error - prevError) / dt;
        prevError = error;
        hasPrev = true;

        return kp * error + ki * integral + kd * derivative;
    }

    void reset() { integral = 0.0; prevError = 0.0; hasPrev = false; }
};

struct BeamMeasurement
{
    double centerX = 0.0;
    double centerY = 0.0;
    double sigmaX = 0.0;
    double sigmaY = 0.0;
};

struct CalibrationMatrix
{
    double m11 = 0.0;
    double m12 = 0.0;
    double m21 = 0.0;
    double m22 = 0.0;
};

// Which axis (or axes) the control loop should actually be allowed to
// move this run. Lets you PID-tune one axis at a time -- the beam center
// and PID output for the un-tuned axis are still computed and logged
// every iteration, but its commanded motor steps are held at zero and it
// doesn't factor into the "settled" check, so it can't interfere with
// tuning the other axis.
enum class TuningAxis
{
    Both,
    XOnly,
    YOnly
};

// Which leg of the ping-pong should get written to the CSV logs. The beam
// still moves back and forth between target A (center) and target B
// (center + move) every run either way -- this only filters what gets
// logged, so a single run's log file reflects one direction cleanly.
// Forward = the leg moving toward target B (the offset target).
// Backward = the leg moving back toward target A (center).
enum class TuneDirection
{
    Forward,
    Backward
};

// =======================================================================
// ---- Small console-input helpers used to gather run-time settings  ----
// =======================================================================

// Prompts for a double, showing 'defaultValue'. Pressing Enter with no
// input accepts the default. Re-prompts on unparsable input.
double promptForDouble(const std::string& prompt, double defaultValue)
{
    while (true)
    {
        std::cout << prompt << " [default " << defaultValue << "]: ";
        std::string line;
        std::getline(std::cin, line);

        if (line.empty()) return defaultValue;

        try
        {
            size_t idx;
            double value = std::stod(line, &idx);
            return value;
        }
        catch (...)
        {
            std::cout << "  Could not parse that as a number, try again.\n";
        }
    }
}

long promptForLong(const std::string& prompt, long defaultValue)
{
    while (true)
    {
        std::cout << prompt << " [default " << defaultValue << "]: ";
        std::string line;
        std::getline(std::cin, line);

        if (line.empty()) return defaultValue;

        try
        {
            size_t idx = 0;
            long value = std::stol(line, &idx);
            if (idx == line.size()) return value;
        }
        catch (...)
        {
        }

        std::cout << "  Could not parse that as an integer, try again.\n";
    }
}

bool promptForYesNo(const std::string& prompt, bool defaultYes)
{
    while (true)
    {
        std::cout << prompt << (defaultYes ? " [Y/n]: " : " [y/N]: ");
        std::string line;
        std::getline(std::cin, line);

        if (line.empty()) return defaultYes;

        char choice = (char)std::tolower((unsigned char)line[0]);
        if (choice == 'y') return true;
        if (choice == 'n') return false;

        std::cout << "  Please enter y or n.\n";
    }
}

// Asks which axis (or axes) the control loop should move this run. Used
// for independent PID tuning of X and Y -- see TuningAxis.
TuningAxis promptForTuningAxis()
{
    std::cout << "\n--- Which axis should the loop actually move? ---\n"
              << "(Both axes are always measured/logged; this just controls what moves.)\n";
    while (true)
    {
        std::cout << "  [B]oth / [X] only / [Y] only [default Both]: ";
        std::string line;
        std::getline(std::cin, line);

        if (line.empty()) return TuningAxis::Both;

        char choice = (char)std::tolower((unsigned char)line[0]);
        if (choice == 'b') return TuningAxis::Both;
        if (choice == 'x') return TuningAxis::XOnly;
        if (choice == 'y') return TuningAxis::YOnly;

        std::cout << "  Please enter B, X, or Y.\n";
    }
}

const char* tuningAxisLabel(TuningAxis axis)
{
    switch (axis)
    {
        case TuningAxis::XOnly: return "X only";
        case TuningAxis::YOnly: return "Y only";
        default:                return "Both";
    }
}

// Asks which leg of the ping-pong (toward target B, or back toward target
// A) should be written to the log files this run. See TuneDirection.
TuneDirection promptForTuneDirection()
{
    std::cout << "\n--- Which direction should be logged? ---\n"
              << "(The beam still ping-pongs both ways; this only filters what's written to the CSVs.)\n";
    while (true)
    {
        std::cout << "  [F]orward (toward target B) / [B]ackward (toward target A) [default Forward]: ";
        std::string line;
        std::getline(std::cin, line);

        if (line.empty()) return TuneDirection::Forward;

        char choice = (char)std::tolower((unsigned char)line[0]);
        if (choice == 'f') return TuneDirection::Forward;
        if (choice == 'b') return TuneDirection::Backward;

        std::cout << "  Please enter F or B.\n";
    }
}

const char* tuneDirectionLabel(TuneDirection direction)
{
    return (direction == TuneDirection::Forward) ? "Forward" : "Backward";
}

// The target index that corresponds to "this iteration is on the
// selected-direction leg" -- target B (idx 1) for Forward, target A
// (idx 0) for Backward.
bool isSelectedDirectionLeg(int targetIdx, TuneDirection direction)
{
    return (direction == TuneDirection::Forward) ? (targetIdx == 1) : (targetIdx == 0);
}

void printCalibrationMatrix(const CalibrationMatrix& matrix)
{
    std::cout << "[" << matrix.m11 << ", " << matrix.m12 << "]\n"
              << "[" << matrix.m21 << ", " << matrix.m22 << "]\n";
}

bool loadCalibrationMatrix(const std::string& filename, CalibrationMatrix& outMatrix)
{
    std::ifstream file(filename);
    if (!file.is_open()) return false;

    bool foundM11 = false, foundM12 = false, foundM21 = false, foundM22 = false;
    std::string line;
    while (std::getline(file, line))
    {
        std::istringstream iss(line);
        std::string key, valueStr;
        if (!std::getline(iss, key, '=') || !std::getline(iss, valueStr)) continue;

        double value = 0.0;
        try
        {
            value = std::stod(valueStr);
        }
        catch (...)
        {
            continue;
        }

        if (key == "m11") { outMatrix.m11 = value; foundM11 = true; }
        else if (key == "m12") { outMatrix.m12 = value; foundM12 = true; }
        else if (key == "m21") { outMatrix.m21 = value; foundM21 = true; }
        else if (key == "m22") { outMatrix.m22 = value; foundM22 = true; }
    }

    return foundM11 && foundM12 && foundM21 && foundM22;
}

bool saveCalibrationMatrix(const std::string& filename, const CalibrationMatrix& matrix)
{
    std::ofstream file(filename);
    if (!file.is_open())
    {
        std::cout << "Failed to open " << filename << " for writing\n";
        return false;
    }

    file << "m11=" << matrix.m11 << "\n";
    file << "m12=" << matrix.m12 << "\n";
    file << "m21=" << matrix.m21 << "\n";
    file << "m22=" << matrix.m22 << "\n";
    return true;
}

bool invertCalibrationMatrix(const CalibrationMatrix& matrix, CalibrationMatrix& outInverse)
{
    double det = matrix.m11 * matrix.m22 - matrix.m12 * matrix.m21;
    if (std::abs(det) < MIN_CALIBRATION_DETERMINANT) return false;

    double invDet = 1.0 / det;
    outInverse.m11 =  matrix.m22 * invDet;
    outInverse.m12 = -matrix.m12 * invDet;
    outInverse.m21 = -matrix.m21 * invDet;
    outInverse.m22 =  matrix.m11 * invDet;
    return true;
}

bool moveAxisAndWait(PicomotorController& pico, int axis, long steps)
{
    if (steps == 0) return true;
    if (!pico.relativeMove(axis, steps))
    {
        std::cout << "Failed to command axis " << axis << " move of " << steps << " steps\n";
        return false;
    }
    return pico.waitForMotionDone(axis, MOTION_TIMEOUT_MS);
}

bool measureBeamCenter(FrameBuffer& frameBuffer,
                       const std::vector<unsigned char>& darkBuffer,
                       int darkWidth,
                       int darkHeight,
                       BeamMeasurement& outMeasurement)
{
    VmbUint32_t width, height;
    std::vector<unsigned char> signalBuffer;
    if (!getLatestFrame(frameBuffer, width, height, signalBuffer, 200))
    {
        std::cout << "Timeout waiting for frame during calibration/measurement\n";
        return false;
    }

    if ((int)width != darkWidth || (int)height != darkHeight)
    {
        std::cout << "Frame size mismatch with dark frame during calibration/measurement\n";
        return false;
    }

    std::vector<unsigned char> corrected(signalBuffer.size());
    for (size_t i = 0; i < signalBuffer.size(); i++)
    {
        int diff = (int)signalBuffer[i] - (int)darkBuffer[i];
        if (diff < 0) diff = 0;
        corrected[i] = (unsigned char)diff;
    }

    double sumX = 0.0, sumY = 0.0, sumIntensity = 0.0;
    for (int y = 0; y < (int)height; y++)
        for (int x = 0; x < (int)width; x++)
        {
            double val = corrected[y * width + x];
            sumX += x * val;
            sumY += y * val;
            sumIntensity += val;
        }

    if (sumIntensity == 0.0)
    {
        std::cout << "Frame is entirely zero intensity during calibration/measurement\n";
        return false;
    }

    double comX = sumX / sumIntensity;
    double comY = sumY / sumIntensity;
    int comXi = (int)std::round(comX);
    int comYi = (int)std::round(comY);

    if (comXi < 0) comXi = 0;
    if (comXi >= (int)width) comXi = (int)width - 1;
    if (comYi < 0) comYi = 0;
    if (comYi >= (int)height) comYi = (int)height - 1;

    std::vector<double> rowSlice, colSlice;
    rowSlice.reserve(width);
    colSlice.reserve(height);
    for (int x = 0; x < (int)width; x++)
        rowSlice.push_back((double)corrected[comYi * width + x]);
    for (int y = 0; y < (int)height; y++)
        colSlice.push_back((double)corrected[y * width + comXi]);

    int rowPeakIdx = findPeakIndex(rowSlice);
    int colPeakIdx = findPeakIndex(colSlice);
    double rowThreshold = rowSlice[rowPeakIdx] * 0.05;
    double colThreshold = colSlice[colPeakIdx] * 0.05;

    double centerX, sigmaX, centerY, sigmaY;
    int ptsX, ptsY;
    bool fitXOk = fitGaussianLeastSquares(rowSlice, rowThreshold, centerX, sigmaX, ptsX);
    bool fitYOk = fitGaussianLeastSquares(colSlice, colThreshold, centerY, sigmaY, ptsY);
    if (!fitXOk || !fitYOk)
    {
        std::cout << "Gaussian fit failed during calibration/measurement\n";
        return false;
    }

    outMeasurement.centerX = centerX;
    outMeasurement.centerY = centerY;
    outMeasurement.sigmaX = sigmaX;
    outMeasurement.sigmaY = sigmaY;
    return true;
}

bool measureAxisCalibrationColumn(FrameBuffer& frameBuffer,
                                  const std::vector<unsigned char>& darkBuffer,
                                  int darkWidth,
                                  int darkHeight,
                                  PicomotorController& pico,
                                  int axis,
                                  long steps,
                                  const BeamMeasurement& baseline,
                                  double& outDxPerStep,
                                  double& outDyPerStep)
{
    if (!moveAxisAndWait(pico, axis, steps)) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(CALIBRATION_SETTLE_MS));

    BeamMeasurement movedMeasurement;
    if (!measureBeamCenter(frameBuffer, darkBuffer, darkWidth, darkHeight, movedMeasurement))
        return false;

    double deltaX = movedMeasurement.centerX - baseline.centerX;
    double deltaY = movedMeasurement.centerY - baseline.centerY;
    if (std::sqrt(deltaX * deltaX + deltaY * deltaY) < MIN_CALIBRATION_PIXEL_SHIFT)
    {
        std::cout << "Calibration move on axis " << axis << " shifted the beam by only "
                  << std::sqrt(deltaX * deltaX + deltaY * deltaY)
                  << " px; increase the calibration step size and try again.\n";
        return false;
    }

    outDxPerStep = deltaX / (double)steps;
    outDyPerStep = deltaY / (double)steps;

    std::cout << "Axis " << axis << " calibration move: dBeam=(" << deltaX << ", " << deltaY
              << ") px for " << steps << " steps\n";

    if (!moveAxisAndWait(pico, axis, -steps)) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(CALIBRATION_SETTLE_MS));
    return true;
}

bool runCalibration(FrameBuffer& frameBuffer,
                    const std::vector<unsigned char>& darkBuffer,
                    int darkWidth,
                    int darkHeight,
                    PicomotorController& pico,
                    CalibrationMatrix& outMatrix)
{
    std::cout << "\n--- Beam-to-motor calibration ---\n";
    std::cout << "The program will move each motor axis, measure how the beam shifts,\n"
              << "and build a 2x2 matrix that maps motor steps to beam motion in pixels.\n";

    long axis1Steps = RunConfig::CALIBRATION_STEPS_AXIS1;
    long axis2Steps = RunConfig::CALIBRATION_STEPS_AXIS2;
    std::cout << "Using configured calibration steps: axis1=" << axis1Steps
              << ", axis2=" << axis2Steps << "\n";
    if (axis1Steps == 0 || axis2Steps == 0)
    {
        std::cout << "Calibration step counts must be non-zero.\n";
        return false;
    }

    BeamMeasurement baseline;
    if (!measureBeamCenter(frameBuffer, darkBuffer, darkWidth, darkHeight, baseline))
        return false;

    std::cout << "Baseline beam center: (" << baseline.centerX << ", " << baseline.centerY << ")\n";

    if (!measureAxisCalibrationColumn(frameBuffer, darkBuffer, darkWidth, darkHeight,
                                      pico, 1, axis1Steps, baseline, outMatrix.m11, outMatrix.m21))
    {
        return false;
    }

    if (!measureBeamCenter(frameBuffer, darkBuffer, darkWidth, darkHeight, baseline))
        return false;

    if (!measureAxisCalibrationColumn(frameBuffer, darkBuffer, darkWidth, darkHeight,
                                      pico, 2, axis2Steps, baseline, outMatrix.m12, outMatrix.m22))
    {
        return false;
    }

    double determinant = outMatrix.m11 * outMatrix.m22 - outMatrix.m12 * outMatrix.m21;
    if (std::abs(determinant) < MIN_CALIBRATION_DETERMINANT)
    {
        std::cout << "Calibration matrix is singular or nearly singular; determinant="
                  << determinant << "\n";
        return false;
    }

    std::cout << "Measured calibration matrix (beam px per motor step):\n";
    printCalibrationMatrix(outMatrix);
    return true;
}

int steer()
{
    ensureDirectories();

    // --- Load exposure/gain params ---
    double exposureTime;
    int width, height;
    if (!loadParams("calibration_params.txt", exposureTime, width, height))
    {
        std::cout << "Failed to load exposure parameters. Run Step 1 first.\n";
        return 1;
    }
    std::cout << "Loaded exposure=" << exposureTime << "\n";
    std::cout << "Loaded frame dimensions: " << width << " x " << height << "\n";


    // --- Load dark frame ---
    std::vector<unsigned char> darkBuffer;
    int darkWidth, darkHeight;
    if (!loadPGM("dark_frame.pgm", darkBuffer, darkWidth, darkHeight))
    {
        std::cout << "Failed to load dark_frame.pgm. Run Step 2 first.\n";
        return 1;
    }
    std::cout << "Loaded dark frame: " << darkWidth << " x " << darkHeight << "\n";

    // --- Start Vimba, open camera, apply settings ---
    VimbaSystem& system = VimbaSystem::GetInstance();
    if (system.Startup() != VmbErrorSuccess)
    {
        std::cout << "Vimba startup failed\n";
        return 1;
    }

    CameraPtrVector cameras;
    system.GetCameras(cameras);
    if (cameras.empty())
    {
        std::cout << "No camera found\n";
        system.Shutdown();
        return 1;
    }

    CameraPtr camera = cameras[0];
    if (camera->Open(VmbAccessModeFull) != VmbErrorSuccess)
    {
        std::cout << "Could not open camera\n";
        system.Shutdown();
        return 1;
    }

    // Cleanup helpers for the various failure points below, so each early
    // return doesn't have to repeat the whole teardown chain by hand.
    auto closeCameraAndShutdown = [&]()
    {
        camera->Close();
        system.Shutdown();
    };

    // --- Set exposure on camera ---
    FeaturePtr exposureFeature;
    VmbErrorType featErr = camera->GetFeatureByName("ExposureTimeAbs", exposureFeature);
    if (featErr != VmbErrorSuccess)
    {
        featErr = camera->GetFeatureByName("ExposureTime", exposureFeature);
        if (featErr != VmbErrorSuccess)
        {
            std::cout << "Could not find ExposureTime feature\n";
            closeCameraAndShutdown();
            return 1;
        }
    }

    if (exposureFeature->SetValue(exposureTime) != VmbErrorSuccess)
    {
        std::cout << "Failed to set exposure time\n";
        closeCameraAndShutdown();
        return 1;
    }

    // --- Apply the requested ROI ---
    // Ensure offset starts at 0,0
    FeaturePtr offsetXFeature, offsetYFeature;
    if (camera->GetFeatureByName("OffsetX", offsetXFeature) == VmbErrorSuccess)
        offsetXFeature->SetValue((VmbInt64_t)0);
    if (camera->GetFeatureByName("OffsetY", offsetYFeature) == VmbErrorSuccess)
        offsetYFeature->SetValue((VmbInt64_t)0);

    FeaturePtr widthFeature, heightFeature;
    if (camera->GetFeatureByName("Width", widthFeature) != VmbErrorSuccess)
    {
        std::cout << "Could not find Width feature\n";
        closeCameraAndShutdown();
        return 1;
    }
    if (camera->GetFeatureByName("Height", heightFeature) != VmbErrorSuccess)
    {
        std::cout << "Could not find Height feature\n";
        closeCameraAndShutdown();
        return 1;
    }

    if (widthFeature->SetValue((VmbInt64_t)width) != VmbErrorSuccess)
    {
        std::cout << "Failed to set Width\n";
        closeCameraAndShutdown();
        return 1;
    }
    if (heightFeature->SetValue((VmbInt64_t)height) != VmbErrorSuccess)
    {
        std::cout << "Failed to set Height\n";
        closeCameraAndShutdown();
        return 1;
    }

    // Keep the requested ROI centered within the camera's maximum ROI.
    if (offsetXFeature && offsetYFeature)
    {
        VmbInt64_t widthMin = 0, widthMax = 0;
        VmbInt64_t heightMin = 0, heightMax = 0;
        widthFeature->GetRange(widthMin, widthMax);
        heightFeature->GetRange(heightMin, heightMax);

        VmbInt64_t desiredOffsetX = (widthMax - (VmbInt64_t)width) / 2;
        VmbInt64_t desiredOffsetY = (heightMax - (VmbInt64_t)height) / 2;
        VmbInt64_t centeredOffsetX = clampToFeatureRange(offsetXFeature, desiredOffsetX);
        VmbInt64_t centeredOffsetY = clampToFeatureRange(offsetYFeature, desiredOffsetY);

        if (offsetXFeature->SetValue(centeredOffsetX) != VmbErrorSuccess ||
            offsetYFeature->SetValue(centeredOffsetY) != VmbErrorSuccess)
        {
            std::cout << "Warning: failed to set centered ROI offsets; using camera defaults\n";
        }
        else
        {
            std::cout << "Centered ROI offsets: OffsetX=" << centeredOffsetX
                      << ", OffsetY=" << centeredOffsetY << "\n";
        }
    }


    // --- Connect to the Picomotor controller ---
    // 'address' is the controller's USB address (0-31), normally 1 unless
    // you've changed it. UsbDll.dll gets installed onto your system by
    // running USBDriverSetup64.msi (from the PicomotorApp package) -- it's
    // not a loose file that ships in the app folder. After running that
    // installer, search C:\Program Files\Newport\ for UsbDll.dll to find
    // its actual path (commonly under a "...\Newport USB Driver\Bin\" or
    // "...\Picomotor Application\Bin\" folder). If it's not sitting next
    // to this .exe, either copy it there or change dllPath below.
    int deviceAddress = 1;
    std::string dllPath = "UsbDll.dll";

    PicomotorController pico;
    if (!pico.connect(deviceAddress, dllPath))
    {
        std::cout << "Could not connect to Picomotor controller at address " << deviceAddress << "\n";
        closeCameraAndShutdown();
        return 1;
    }
    std::cout << "Connected to Picomotor controller.\n";

    auto disconnectPicoAndShutdown = [&]()
    {
        pico.disconnect();
        closeCameraAndShutdown();
    };

    // start the continuous acquisition thread and queue up the buffers
    FrameBuffer frameBuffer;
    IFrameObserverPtr observer;
    std::vector<FramePtr> acquisitionFrames;

    if (!startContinuousAcquisition(camera, frameBuffer, observer, acquisitionFrames))
    {
        std::cout << "Failed to start continuous acquisition -- aborting.\n";
        disconnectPicoAndShutdown();
        return 1;
    }

    auto stopAcquisitionAndShutdown = [&]()
    {
        stopContinuousAcquisition(camera, acquisitionFrames);
        disconnectPicoAndShutdown();
    };

    CalibrationMatrix calibrationMatrix;
    CalibrationMatrix inverseCalibrationMatrix;
    bool haveCalibration = false;

    if (fs::exists(CALIBRATION_MATRIX_FILE) && loadCalibrationMatrix(CALIBRATION_MATRIX_FILE, calibrationMatrix))
    {
        std::cout << "\nFound saved calibration matrix in " << CALIBRATION_MATRIX_FILE << ":\n";
        printCalibrationMatrix(calibrationMatrix);
        haveCalibration = RunConfig::USE_SAVED_CALIBRATION_MATRIX;
        std::cout << "Using runtime config: USE_SAVED_CALIBRATION_MATRIX="
                  << (RunConfig::USE_SAVED_CALIBRATION_MATRIX ? "true" : "false") << "\n";
    }

    if (!haveCalibration)
    {
        if (!runCalibration(frameBuffer, darkBuffer, darkWidth, darkHeight, pico, calibrationMatrix))
        {
            std::cout << "Calibration failed -- aborting steering run.\n";
            stopAcquisitionAndShutdown();
            return 1;
        }

        if (!saveCalibrationMatrix(CALIBRATION_MATRIX_FILE, calibrationMatrix))
        {
            std::cout << "Warning: calibration succeeded, but saving the matrix failed.\n";
        }
        else
        {
            std::cout << "Saved calibration matrix to " << CALIBRATION_MATRIX_FILE << "\n";
        }
    }

    if (!invertCalibrationMatrix(calibrationMatrix, inverseCalibrationMatrix))
    {
        std::cout << "Calibration matrix could not be inverted; re-run calibration with larger, non-degenerate moves.\n";
        stopAcquisitionAndShutdown();
        return 1;
    }

    std::cout << "Inverse calibration matrix (motor steps per beam pixel):\n";
    printCalibrationMatrix(inverseCalibrationMatrix);

    // -------------------------------------------------------------
    // --- Ask the user for PER-AXIS PID gains, and for how far    ---
    // --- (in pixels) to move in X and Y. Target A starts at the  ---
    // --- frame center and Target B is the requested offset.      ---
    // --- Also ask which axis should actually be allowed to move, ---
    // --- so X and Y can be PID-tuned independently.               ---
    // -------------------------------------------------------------
    double frameCenterX = darkWidth / 2.0;
    double frameCenterY = darkHeight / 2.0;

    double pidKpX = RunConfig::PID_KP_X;
    double pidKiX = RunConfig::PID_KI_X;
    double pidKdX = RunConfig::PID_KD_X;

    double pidKpY = RunConfig::PID_KP_Y;
    double pidKiY = RunConfig::PID_KI_Y;
    double pidKdY = RunConfig::PID_KD_Y;

    double deltaX = RunConfig::MOVE_DELTA_X;
    double deltaY = RunConfig::MOVE_DELTA_Y;

    double switchDelaySeconds = RunConfig::SWITCH_DELAY_SECONDS;

    TuningAxis tuningAxis = TuningAxis::Both;
    {
        std::string axisValue = RunConfig::TUNING_AXIS ? RunConfig::TUNING_AXIS : "both";
        std::transform(axisValue.begin(), axisValue.end(), axisValue.begin(), [](unsigned char c) { return (char)std::tolower(c); });
        if (axisValue == "x" || axisValue == "xonly") tuningAxis = TuningAxis::XOnly;
        else if (axisValue == "y" || axisValue == "yonly") tuningAxis = TuningAxis::YOnly;
    }

    TuneDirection tuneDirection = TuneDirection::Forward;
    {
        std::string directionValue = RunConfig::LOG_DIRECTION ? RunConfig::LOG_DIRECTION : "forward";
        std::transform(directionValue.begin(), directionValue.end(), directionValue.begin(), [](unsigned char c) { return (char)std::tolower(c); });
        if (directionValue == "backward" || directionValue == "back")
            tuneDirection = TuneDirection::Backward;
    }

    double targetX[2] = { frameCenterX, frameCenterX + deltaX };
    double targetY[2] = { frameCenterY, frameCenterY + deltaY };
    int currentTargetIdx = 0;

    std::cout << "\nUsing X gains: Kp=" << pidKpX << " Ki=" << pidKiX << " Kd=" << pidKdX << "\n";
    std::cout << "Using Y gains: Kp=" << pidKpY << " Ki=" << pidKiY << " Kd=" << pidKdY << "\n";
    std::cout << "Target A (start/center) = (" << targetX[0] << ", " << targetY[0] << ")   "
              << "Target B (center + move) = (" << targetX[1] << ", " << targetY[1] << ")\n";
    std::cout << "Tuning axis: " << tuningAxisLabel(tuningAxis) << "\n";
    std::cout << "Logging direction: " << tuneDirectionLabel(tuneDirection) << "\n";

    std::cout << "\nCamera + Picomotor configured. Starting closed-loop centering.\n";
    std::cout << "Press 'q' at any time to stop.\n\n";

    if (RunConfig::PROMPT_BEFORE_PID_START)
    {
        std::cout << "Press Enter to begin PID loop...";
        std::string beginLine;
        std::getline(std::cin, beginLine);
    }

    PIDController pidX(pidKpX, pidKiX, pidKdX, PID_INTEGRAL_LIMIT);
    PIDController pidY(pidKpY, pidKiY, pidKdY, PID_INTEGRAL_LIMIT);

    auto lastSaveTime = std::chrono::steady_clock::now();
    auto lastPidTime  = std::chrono::steady_clock::now();
    auto lastIntensityLogTime = std::chrono::steady_clock::now();
    int savedFrameCount = 0;

    auto lastWarningTime = std::chrono::steady_clock::now();

    // --- Settle / ping-pong bookkeeping ---
    bool timingResettle = false;         // true once we've switched targets and are waiting to resettle
    auto targetSwitchTime = std::chrono::steady_clock::now(); // stamped whenever we switch targets
    int settleEventCount = 0;

    // CSV log of every iteration for later PID tuning.
    // selectedDirectionLeg marks whether this row is on the configured
    // forward/backward leg.
    std::string axisTag = (tuningAxis == TuningAxis::XOnly) ? "X" :
                           (tuningAxis == TuningAxis::YOnly) ? "Y" : "XY";
    std::string directionTag = tuneDirectionLabel(tuneDirection);
    std::string logTag = axisTag + "_" + directionTag;
    std::ofstream logFile(LOGS_DIR + "/beam_position_log_" + std::to_string(deltaX) + "_" + std::to_string(deltaY)
                          + "_CALIBRATED_" + logTag + ".csv");
    if (!logFile.is_open())
    {
        std::cout << "Warning: Could not open beam_position_log_" << deltaX << "_" << deltaY << "_CALIBRATED_" << logTag << ".csv for writing\n";
    }
    else
    {
        logFile << "iteration,targetIdx,targetX,targetY,offsetX,realOffsetX,offsetY,realOffsetY,sigmaX,sigmaY,step1,step2,moved,axis1DurationMs,axis2DurationMs,selectedDirectionLeg\n";
    }

    // Separate log of each settle/switch event and how long resettling took
    std::string settleLogFileName = LOGS_DIR + "/settle_events_log_" + std::to_string(deltaX) + "_" + std::to_string(deltaY)
                                    + "_CALIBRATED_" + logTag + ".csv";
    std::ofstream settleLogFile(settleLogFileName);
    if (!settleLogFile.is_open())
    {
        std::cout << "Warning: Could not open " << settleLogFileName << " for writing\n";
    }
    else
    {
        settleLogFile << "event,targetIdx,targetX,targetY,resettleTimeSeconds\n";
    }

    for (int iteration = 1; iteration <= MAX_ITERATIONS; iteration++)
    {
        if (_kbhit())
        {
            char ch = _getch();
            if (ch == 'q' || ch == 'Q')
            {
                std::cout << "\n'q' pressed -- stopping loop.\n";
                break;
            }
        }

        std::chrono::steady_clock::time_point frameStartTime = std::chrono::steady_clock::now();

        VmbUint32_t width, height; // actual frame size returned by the camera
        std::vector<unsigned char> signalBuffer; // raw frame from the camera

        if (!getLatestFrame(frameBuffer, width, height, signalBuffer, 100))
        {
            std::cout << "Timeout waiting for frame from camera, skipping iteration\n";
            continue;
        }

        if ((int)width != darkWidth || (int)height != darkHeight)
        {
            std::cout << "Frame size mismatch with dark frame, skipping\n";
            continue;
        }

        // char means byte, unsigned means positive values
        std::vector<unsigned char> corrected(signalBuffer.size());
        for (size_t i = 0; i < signalBuffer.size(); i++)
        {
            int diff = (int)signalBuffer[i] - (int)darkBuffer[i]; // subtract int forms
            if (diff < 0) diff = 0; // dark subtraction can produce negative values, clamp to 0
            corrected[i] = (unsigned char)diff; // force back to unsigned char
        }

        // now we compute COM of the frame to get a rough estimate of the beam center
        double sumX = 0, sumY = 0, sumIntensity = 0;
        unsigned char peakCorrected = 0;
        for (int y = 0; y < (int)height; y++)
            for (int x = 0; x < (int)width; x++)
            {
                unsigned char px = corrected[y * width + x];
                if (px > peakCorrected) peakCorrected = px;

                double val = px;
                sumX += x * val;
                sumY += y * val;
                sumIntensity += val;
            }

        if (sumIntensity == 0)
        {
            std::cout << "Frame is entirely zero intensity, skipping\n";
            continue;
        }

        auto intensityNow = std::chrono::steady_clock::now();
        if (intensityNow - lastIntensityLogTime >= std::chrono::seconds(1))
        {
            double meanCorrected = sumIntensity / (static_cast<double>(width) * static_cast<double>(height));
            std::cout << "[intensity] mean=" << meanCorrected
                      << " peak=" << static_cast<int>(peakCorrected)
                      << " (iter " << iteration << ")\n";
            lastIntensityLogTime = intensityNow;
        }

        double comX = sumX / sumIntensity;
        double comY = sumY / sumIntensity;
        int comXi = (int)std::round(comX); // ROUNDED COMX
        int comYi = (int)std::round(comY); // ROUNDED COMY
        
        // IF COM IS OUTSIDE OF ROI, HOLD IT ON BOUNDARY
        // NOTE: this might be confusing if beam is well outside ROI but maybe not a big deal?
        if (comXi < 0) comXi = 0;
        if (comXi >= (int)width) comXi = (int)width - 1;
        if (comYi < 0) comYi = 0;
        if (comYi >= (int)height) comYi = (int)height - 1;

        
        std::vector<double> rowSlice, colSlice; // we use the extra 64-bit precision of double here bc Gaussian fitting involves log which wants doubles
        for (int x = 0; x < (int)width; x++) // takes a horizontal slice around the COM Y coordinate
            rowSlice.push_back((double)corrected[comYi * width + x]); // equivalent to .append in python
        for (int y = 0; y < (int)height; y++) // take a vertical slice around the COM X coordinate
            colSlice.push_back((double)corrected[y * width + comXi]); // equivalent to .append in python

        // this is just to get thresholds for the Gaussian fit, we don't use the peak values themselves
        int rowPeakIdx = findPeakIndex(rowSlice);
        int colPeakIdx = findPeakIndex(colSlice);
        double rowThreshold = rowSlice[rowPeakIdx] * 0.05;
        double colThreshold = colSlice[colPeakIdx] * 0.05;

        double centerX, sigmaX, centerY, sigmaY;
        int ptsX, ptsY;
        bool fitXOk = fitGaussianLeastSquares(rowSlice, rowThreshold, centerX, sigmaX, ptsX);
        bool fitYOk = fitGaussianLeastSquares(colSlice, colThreshold, centerY, sigmaY, ptsY);

        std::cout << "Beam Size: " << sigmaX << "," << sigmaY << "\n";

        long step1 = 0, step2 = 0;
        bool moved = false;
        long axis1DurationMs = 0, axis2DurationMs = 0;
        double offsetX = 0.0, offsetY = 0.0, realOffsetX = 0.0, realOffsetY = 0.0;

        double curTargetX = targetX[currentTargetIdx];
        double curTargetY = targetY[currentTargetIdx];
        int logTargetIdx = currentTargetIdx; // snapshot before any in-iteration switch

        if (fitXOk && fitYOk)
        {
            // --- Possible-clipping check: COM vs. Gaussian-fit center divergence ---
            // COM is a model-free measurement over the whole frame; the
            // Gaussian fit assumes a symmetric profile from one row/column
            // slice. A clean beam should have these agree closely -- see
            // conversation for why clipping can pull them apart.
            bool notclipped = true;
            double comCenterDivergence = std::sqrt(
                (centerX - comX) * (centerX - comX) + (centerY - comY) * (centerY - comY));
            
            if (comCenterDivergence > COM_CENTER_DIVERGENCE_THRESHOLD)
            {
                notclipped = false;
                if (std::chrono::steady_clock::now() - lastWarningTime > std::chrono::milliseconds(1000))
                {
                    lastWarningTime = std::chrono::steady_clock::now();
                    std::cout << "WARNING: possible beam clipping -- COM (" << comX << ", " << comY
                            << ") and Gaussian fit center (" << centerX << ", " << centerY
                            << ") diverge by " << comCenterDivergence << " px\n";
                }
            }

            offsetX = centerX - curTargetX;
            offsetY = centerY - curTargetY;

            double inverseCalMatDeterminant = inverseCalibrationMatrix.m11 * inverseCalibrationMatrix.m22
                                             - inverseCalibrationMatrix.m12 * inverseCalibrationMatrix.m21;
            if (std::abs(inverseCalMatDeterminant) < MIN_CALIBRATION_DETERMINANT)
            {
                std::cerr << "Error: Calibration matrix determinant too small\n";
                return -1;
            }

            // "real" offsets: the requested pixel move for each axis is scaled
            // down by how "pure" that axis's effect is on its own motor
            // (i.e. how much the other axis's motor would otherwise have to
            // fight crosstalk to hit it exactly). This keeps the settle
            // check honest when one motor axis has to compensate for the
            // other's cross-coupling. Column 1 of the inverse calibration
            // matrix (m11, m21) is X's effect on the two motor axes; column 2
            // (m12, m22) is Y's.
            double realRatioX = std::abs(inverseCalibrationMatrix.m11)
                / std::sqrt(inverseCalibrationMatrix.m11 * inverseCalibrationMatrix.m11
                          + inverseCalibrationMatrix.m21 * inverseCalibrationMatrix.m21);
            double realRatioY = std::abs(inverseCalibrationMatrix.m22)
                / std::sqrt(inverseCalibrationMatrix.m22 * inverseCalibrationMatrix.m22
                          + inverseCalibrationMatrix.m12 * inverseCalibrationMatrix.m12);

            std::cout << "Real axis ratios: X=" << realRatioX << " Y=" << realRatioY << "\n";
            
            double realDeltaX = realRatioX * deltaX;
            double realDeltaY = realRatioY * deltaY;

            double realTargetX[2] = { frameCenterX, frameCenterX + realDeltaX };
            double realTargetY[2] = { frameCenterY, frameCenterY + realDeltaY };
            double realCurTargetX = realTargetX[currentTargetIdx];
            double realCurTargetY = realTargetY[currentTargetIdx];

            realOffsetX = centerX - realCurTargetX;
            realOffsetY = centerY - realCurTargetY;

            // Only the axis/axes actually being tuned this run count toward
            // the "settled" decision -- see TuningAxis.
            bool xInTolerance = (tuningAxis == TuningAxis::YOnly) || (std::abs(realOffsetX) < PIXEL_TOLERANCE);
            bool yInTolerance = (tuningAxis == TuningAxis::XOnly) || (std::abs(realOffsetY) < PIXEL_TOLERANCE);

            if (xInTolerance && yInTolerance)
            {
                pidX.reset();
                pidY.reset();

                // We've just settled at the current target. If this settle
                // was the result of a switch, this is the moment the beam
                // finished resettling -- log how long that took.
                if (timingResettle)
                {
                    double resettleSeconds = std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - targetSwitchTime).count();
                    std::cout << "Resettled at target " << (currentTargetIdx == 0 ? "A" : "B")
                                << " (" << curTargetX << ", " << curTargetY << ") in "
                                << resettleSeconds << " s\n";

                    settleEventCount++;
                    settleLogFile << settleEventCount << "," << currentTargetIdx << ","
                                  << curTargetX << "," << curTargetY << "," << resettleSeconds << "\n";
                }
                else
                {
                    std::cout << "Settled at initial target "
                                << (currentTargetIdx == 0 ? "A" : "B")
                                << " (" << curTargetX << ", " << curTargetY << ")\n";
                }


                // this is to just sit at our target for a moment before switching to the other target
                if (switchDelaySeconds > 0.0)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds((int)(switchDelaySeconds * 1000)));
                }

                // Ping-pong to the other target and start timing the
                // resettle for next time.
                currentTargetIdx = 1 - currentTargetIdx;
                targetSwitchTime = std::chrono::steady_clock::now();
                timingResettle = true;
                pidX.reset();
                pidY.reset();

                std::cout << "Switching to target " << (currentTargetIdx == 0 ? "A" : "B")
                            << " (" << targetX[currentTargetIdx] << ", " << targetY[currentTargetIdx]
                            << ")\n";

                std::chrono::steady_clock::time_point frameEndTime = std::chrono::steady_clock::now();
                auto frameDurationMs = std::chrono::duration<double, std::milli>(frameEndTime - frameStartTime).count();
                std::cout << "[Iter " << iteration << "] Movementless round in " << frameDurationMs << " ms\n";
            }
            else if (notclipped)
            {
                auto now = std::chrono::steady_clock::now();
                double dt = std::chrono::duration<double>(now - lastPidTime).count();
                lastPidTime = now;
                if (dt <= 0.0) dt = 0.05; // guard against a zero/negative first dt

                // PID error = offset; output = correction needed to null the
                // error, so the desired pixel-space move is the negative of it.
                // Both axes' PID controllers keep running every iteration
                // (so their internal state stays meaningful), but the
                // commanded steps for a non-tuned axis are zeroed below.
                double pidOutX = pidX.compute(offsetX, dt);
                double pidOutY = pidY.compute(offsetY, dt);
                double correctionPxX = -pidOutX;
                double correctionPxY = -pidOutY;

                double stepF1 = inverseCalibrationMatrix.m11 * correctionPxX
                              + inverseCalibrationMatrix.m12 * correctionPxY;
                double stepF2 = inverseCalibrationMatrix.m21 * correctionPxX
                              + inverseCalibrationMatrix.m22 * correctionPxY;

                step1 = (long)std::round(stepF1);
                step2 = (long)std::round(stepF2);

                if (tuningAxis == TuningAxis::YOnly) step1 = 0;
                if (tuningAxis == TuningAxis::XOnly) step2 = 0;

                step1 = std::max(-MAX_STEPS_PER_MOVE, std::min(MAX_STEPS_PER_MOVE, step1));
                step2 = std::max(-MAX_STEPS_PER_MOVE, std::min(MAX_STEPS_PER_MOVE, step2));

                std::chrono::steady_clock::time_point frameEndTime = std::chrono::steady_clock::now();
                auto frameDurationMs = std::chrono::duration<double, std::milli>(frameEndTime - frameStartTime).count();
                std::cout << "[Iter " << iteration << "] Pre movement done in " << frameDurationMs << " ms\n";

                if (step1 != 0 || step2 != 0)
                {
                    // Move the larger correction first, then the smaller one,
                    // so a big move on one axis doesn't wait behind a tiny
                    // move on the other -- but always command both when both
                    // are non-zero, rather than only ever moving one axis.
                    bool axis1First = std::abs(step1) >= std::abs(step2);
                    std::cout << "[Iter " << iteration << "] Commanding calibrated move, axis order "
                              << (axis1First ? "1 then 2" : "2 then 1") << "\n";

                    auto runAxisMove = [&](int axis, long steps, long& durationMs)
                    {
                        if (steps == 0) return;
                        std::chrono::steady_clock::time_point beforeMove = std::chrono::steady_clock::now();
                        long initialPosition = pico.getPosition(axis);
                        bool moveOk = moveAxisAndWait(pico, axis, steps);
                        long finalPosition = pico.getPosition(axis);
                        std::chrono::steady_clock::time_point afterMove = std::chrono::steady_clock::now();
                        durationMs = std::chrono::duration_cast<std::chrono::milliseconds>(afterMove - beforeMove).count();
                        std::cout << "Axis " << axis << " moved " << (finalPosition - initialPosition)
                                  << " steps in " << durationMs << " ms\n";
                        if (moveOk) moved = true;
                    };

                    if (axis1First)
                    {
                        runAxisMove(1, step1, axis1DurationMs);
                        //runAxisMove(2, step2, axis2DurationMs);
                    }
                    else
                    {
                        runAxisMove(2, step2, axis2DurationMs);
                        //runAxisMove(1, step1, axis1DurationMs);
                    }
                }
            }

            bool selectedDirectionLeg = isSelectedDirectionLeg(logTargetIdx, tuneDirection);
            logFile << iteration << "," << logTargetIdx << "," << curTargetX << "," << curTargetY << ","
                     << offsetX << "," << realOffsetX << "," << offsetY << "," << realOffsetY << ","
                     << sigmaX << "," << sigmaY << "," << step1 << "," << step2 << ","
                     << (moved ? 1 : 0) << "," << axis1DurationMs << "," << axis2DurationMs << ","
                     << (selectedDirectionLeg ? 1 : 0) << "\n";
        }
        else
        {
            std::cout << "Fit failed this iteration (COM: " << comX << ", " << comY << ")\n";
            bool selectedDirectionLeg = isSelectedDirectionLeg(logTargetIdx, tuneDirection);
            logFile << iteration << "," << logTargetIdx << "," << curTargetX << "," << curTargetY
                     << ",,,,,,,,0,0,0,," << (selectedDirectionLeg ? 1 : 0) << "\n";
        }

        // --- Save a frame once per second, into its own folder ---
        auto now = std::chrono::steady_clock::now();
        double secondsSinceLastSave = std::chrono::duration<double>(now - lastSaveTime).count();
        if (secondsSinceLastSave >= 1.0)
        {
            savedFrameCount++;
            char filename[64];
            snprintf(filename, sizeof(filename), "live_frame_%04d.pgm", savedFrameCount);
            savePGM(FRAMES_DIR + "/" + filename, corrected, width, height);
            logFile.flush();
            settleLogFile.flush();
            lastSaveTime = now;
        }
    }

    std::cout << "\nLoop ended. Saved " << savedFrameCount << " frames to " << FRAMES_DIR << "\n";
    std::cout << "Recorded " << settleEventCount << " resettle event(s) in "
              << settleLogFileName << "\n";
    
    logFile.close();
    settleLogFile.close();
    stopAcquisitionAndShutdown();

    return 0;
}