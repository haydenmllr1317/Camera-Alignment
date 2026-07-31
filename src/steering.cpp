 #define NOMINMAX
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <cmath>
#include <chrono>
#include <thread>
#include <filesystem>
#include <conio.h>    // _kbhit(), _getch() -- Windows only
#include <windows.h>  // serial port I/O for the Picomotor -- Windows only
#include <VimbaCPP/Include/VimbaCPP.h>
#include "steering.h"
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

void ensureDirectories()
{
    fs::create_directories(FRAMES_DIR);
    fs::create_directories(LOGS_DIR);
}

// ---------------------------------------------------------------------
// Tunable constants -- these are now only used as the *defaults* shown
// to the user when prompting for PID gains / target positions. The
// values actually used by the control loop are read from stdin in
// main() (see promptForDouble / the PID + target setup block).
// ---------------------------------------------------------------------
const double PIXEL_TOLERANCE      = 1.0;    // px; below this, don't bother moving (deadband)
const long   MAX_STEPS_PER_MOVE   = 5000;   // clamp so a bad fit/integral spike can't slam the stage
const int    MOTION_TIMEOUT_MS    = 15000;  // how long to wait for a move to finish before giving up

// Default PID gains operate on pixel error -> desired pixel correction,
// which is now used DIRECTLY as a step count (no calibration matrix in
// between). Since there's no matrix to absorb the true steps-per-pixel
// ratio anymore, these gains implicitly need to account for it -- that's
// why X and Y each get their own independently-tunable gain set below.
const double DEFAULT_PID_KPX = 20.75;
const double DEFAULT_PID_KIX = 0.5;
const double DEFAULT_PID_KDX = 0.0;
const double DEFAULT_PID_KPY = 27.0;
const double DEFAULT_PID_KIY = 0.05;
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
const double COM_CENTER_DIVERGENCE_THRESHOLD = 5.0; // px

// I think this isn't a good metric anymore, so deleting it
// // A clean beam profile is smooth; a hard edge in the intensity profile
// // (a big jump between two adjacent pixels) can indicate the beam was
// // clipped by something upstream. Only counted when the dimmer of the two
// // pixels is above INTENSITY_JUMP_MIN_VALUE, so we don't trigger on plain
// // read noise near the dark floor.
// const double INTENSITY_JUMP_RATIO     = 5.0;
// const double INTENSITY_JUMP_MIN_VALUE = 2.0;


bool loadPGM(const std::string& filename, std::vector<unsigned char>& buffer,
             int& width, int& height)
{
    std::ifstream file(filename, std::ios::binary);
    if (!file.is_open())
    {
        std::cout << "Failed to open " << filename << "\n";
        return false;
    }

    std::string magic;
    file >> magic;
    if (magic != "P5") return false;

    file >> width >> height;
    int maxVal;
    file >> maxVal;
    file.get();

    size_t totalPixels = (size_t)width * (size_t)height;
    buffer.resize(totalPixels);
    file.read(reinterpret_cast<char*>(buffer.data()), totalPixels);

    return (bool)file || file.eof();
}

// this is juust doing inv(X^T X)*X^T y to solve for the least-squares fit of a Gaussian to a 1D slice of the beam
bool solve3x3(double A[3][3], double b[3], double x[3])
{
    double det = A[0][0]*(A[1][1]*A[2][2] - A[1][2]*A[2][1])
               - A[0][1]*(A[1][0]*A[2][2] - A[1][2]*A[2][0])
               + A[0][2]*(A[1][0]*A[2][1] - A[1][1]*A[2][0]);

    if (std::abs(det) < 1e-12) return false;
    double invDet = 1.0 / det;

    x[0] = invDet * (b[0]*(A[1][1]*A[2][2]-A[1][2]*A[2][1]) - A[0][1]*(b[1]*A[2][2]-A[1][2]*b[2]) + A[0][2]*(b[1]*A[2][1]-A[1][1]*b[2]));
    x[1] = invDet * (A[0][0]*(b[1]*A[2][2]-A[1][2]*b[2]) - b[0]*(A[1][0]*A[2][2]-A[1][2]*A[2][0]) + A[0][2]*(A[1][0]*b[2]-b[1]*A[2][0]));
    x[2] = invDet * (A[0][0]*(A[1][1]*b[2]-b[1]*A[2][1]) - A[0][1]*(A[1][0]*b[2]-b[1]*A[2][0]) + b[0]*(A[1][0]*A[2][1]-A[1][1]*A[2][0]));

    return true;
}

// reminder to myself, & is a reference (NOT A POINTER). reference just points to the previously defined variable
bool fitGaussianLeastSquares(const std::vector<double>& slice, double noiseThreshold,
                              double& center, double& sigma, int& pointsUsed)
{
    double Sx0=0, Sx1=0, Sx2=0, Sx3=0, Sx4=0, Sy0=0, Sy1=0, Sy2=0;
    pointsUsed = 0; // number of points used in the fit (above noise threshold aka not totally dark points)

    // these entries might seem weird, but they are just X^T X and X^T y to make math simpler.
    for (size_t i = 0; i < slice.size(); i++)
    {
        double val = slice[i];
        if (val <= noiseThreshold) continue; // skip noisy dark pixels as will just screw up the fit.

        double x = (double)i;
        double y = std::log(val);
        double x2 = x*x, x3 = x2*x, x4 = x2*x2;

        Sx0 += 1.0; Sx1 += x; Sx2 += x2; Sx3 += x3; Sx4 += x4;
        Sy0 += y; Sy1 += x*y; Sy2 += x2*y;
        pointsUsed++;
    }

    if (pointsUsed < 5) return false;

    double A[3][3] = { {Sx4,Sx3,Sx2}, {Sx3,Sx2,Sx1}, {Sx2,Sx1,Sx0} };
    double B[3] = { Sy2, Sy1, Sy0 };
    double coeffs[3];

    if (!solve3x3(A, B, coeffs)) return false;

    double a = coeffs[0];
    double b = coeffs[1];

    if (a >= 0) return false;

    center = -b / (2.0 * a);
    sigma = std::sqrt(-1.0 / (2.0 * a));

    return true;
}

// Simply just finds the index of the maximum value in a slice. Used to seed the Gaussian fit.
int findPeakIndex(const std::vector<double>& slice)
{
    if (slice.empty())
    {
        std::cout << "Warning: findPeakIndex called with empty slice\n";
        return 0;
    }
    
    int peakIdx = 0;
    double peakVal = slice[0];
    for (size_t i = 1; i < slice.size(); i++)
        if (slice[i] > peakVal) { peakVal = slice[i]; peakIdx = (int)i; }
    return peakIdx;
}

//I DON'T THINK THIS IS A VALUABLE METRIC RN
// Scans a 1D slice for any pair of adjacent pixels whose intensity ratio
// exceeds INTENSITY_JUMP_RATIO in either direction (a sudden jump up OR a
// sudden dropoff), as long as the dimmer of the two pixels is above
// INTENSITY_JUMP_MIN_VALUE (so ordinary read noise near the dark floor
// doesn't trigger it). A clean Gaussian profile is smooth; a hard edge
// like this can be a sign the beam was clipped by something upstream.
// outIndex is set to the lower index of the offending pair on a hit.
// bool hasSuddenIntensityJump(const std::vector<double>& slice, int& outIndex)
// {
//     for (size_t i = 0; i + 1 < slice.size(); i++)
//     {
//         double a = slice[i];
//         double b = slice[i + 1];
//         double smaller = std::min(a, b);
//         double larger  = std::max(a, b);

//         if (smaller < INTENSITY_JUMP_MIN_VALUE) continue; // near dark floor, ignore

//         if (larger / smaller >= INTENSITY_JUMP_RATIO)
//         {
//             outIndex = (int)i;
//             return true;
//         }
//     }
//     return false;
// }


const int NUM_ACQUISITION_BUFFERS = 5; // small pipeline; raise if you see frequent getLatestFrame timeouts
 
struct FrameBuffer
{
    std::mutex mutex;
    std::condition_variable cv;
    bool hasNewFrame = false;
    VmbUint32_t width = 0;
    VmbUint32_t height = 0;
    std::vector<unsigned char> data;
};
 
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
 
// Call once, right before you want frames to start streaming. Leaves the
// camera acquiring continuously until stopContinuousAcquisition() is called.
bool startContinuousAcquisition(CameraPtr camera, FrameBuffer& frameBuffer,
                                IFrameObserverPtr& outObserver,
                                std::vector<FramePtr>& outFrames)
{
    // in case a program was stopped mid-acquisition, try to stop it first. Ignore errors.
    FeaturePtr preemptiveStopFeature;
    if (camera->GetFeatureByName("AcquisitionStop", preemptiveStopFeature) == VmbErrorSuccess)
        preemptiveStopFeature->RunCommand();
    
    // set acquisition mode to continuous and start acquisition
    FeaturePtr acquisitionModeFeature;
    VmbErrorType err = camera->GetFeatureByName("AcquisitionMode", acquisitionModeFeature);
    if (err != VmbErrorSuccess)
    {
        std::cout << "GetFeatureByName(AcquisitionMode) failed, error=" << err << "\n";
        return false;
    }

    err = acquisitionModeFeature->SetValue("Continuous");
    if (err != VmbErrorSuccess)
    {
        std::cout << "SetValue(AcquisitionMode, Continuous) failed, error=" << err << "\n";
        
        bool readable = false, writable = false;
        acquisitionModeFeature->IsReadable(readable);
        acquisitionModeFeature->IsWritable(writable);
        std::cout << "AcquisitionMode readable=" << readable << ", writable=" << writable << "\n";

        std::string currentVal;
        if (acquisitionModeFeature->GetValue(currentVal) == VmbErrorSuccess)
            std::cout << "AcquisitionMode current value=" << currentVal << "\n";
        
        return false;
    }

    VmbInt64_t payloadSize = 0;
    FeaturePtr payloadFeature;
    if (camera->GetFeatureByName("PayloadSize", payloadFeature) != VmbErrorSuccess ||
        payloadFeature->GetValue(payloadSize) != VmbErrorSuccess)
    {
        std::cout << "Could not read PayloadSize\n";
        return false;
    }
 
    outObserver = IFrameObserverPtr(new ContinuousFrameObserver(camera, &frameBuffer));
 
    outFrames.clear();
    // creates NUM_ACQUISITION_BUFFERS space for frames and attach observer to each frame
    for (int i = 0; i < NUM_ACQUISITION_BUFFERS; i++)
    {
        FramePtr pFrame(new Frame(payloadSize));
        pFrame->RegisterObserver(outObserver);
        if (camera->AnnounceFrame(pFrame) != VmbErrorSuccess)
        {
            std::cout << "AnnounceFrame failed on buffer " << i << "\n";
            return false;
        }
        outFrames.push_back(pFrame);
    }
 
    // move into capture mode
    if (camera->StartCapture() != VmbErrorSuccess)
    {
        std::cout << "StartCapture failed\n";
        return false;
    }
 
    // queue all the frames so the camera can start filling them
    for (auto& pFrame : outFrames)
    {
        if (camera->QueueFrame(pFrame) != VmbErrorSuccess)
        {
            std::cout << "QueueFrame failed\n";
            return false;
        }
    }
 
    FeaturePtr acquisitionStartFeature;
    if (camera->GetFeatureByName("AcquisitionStart", acquisitionStartFeature) != VmbErrorSuccess ||
        acquisitionStartFeature->RunCommand() != VmbErrorSuccess)
    {
        std::cout << "AcquisitionStart command failed\n";
        return false;
    }
 
    return true;
}
 
// Call once, after your tracking loop is done, before closing the camera.
void stopContinuousAcquisition(CameraPtr camera, std::vector<FramePtr>& frames)
{
    FeaturePtr acquisitionStopFeature;
    if (camera->GetFeatureByName("AcquisitionStop", acquisitionStopFeature) == VmbErrorSuccess)
        acquisitionStopFeature->RunCommand();
 
    camera->EndCapture();
    camera->FlushQueue();
    camera->RevokeAllFrames();
    frames.clear();
}
 
// Drop-in replacement for the captureFrame() call inside the tracking
// loop. Blocks up to timeoutMs waiting for the observer to deliver a new
// frame, then copies it out. Returns false on timeout (treat like the old
// "capture failed, skipping this iteration" case).
bool getLatestFrame(FrameBuffer& frameBuffer, VmbUint32_t& outWidth, VmbUint32_t& outHeight,
                    std::vector<unsigned char>& outBuffer, int timeoutMs = 100)
{
    std::unique_lock<std::mutex> lock(frameBuffer.mutex);
    bool gotFrame = frameBuffer.cv.wait_for(lock, std::chrono::milliseconds(timeoutMs),
                                            [&frameBuffer] { return frameBuffer.hasNewFrame; });
    if (!gotFrame) return false;
 
    outWidth = frameBuffer.width;
    outHeight = frameBuffer.height;
    outBuffer = frameBuffer.data; // one copy out to the caller's buffer
    frameBuffer.hasNewFrame = false;
    return true;
}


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
// ---- error space; the output is now used DIRECTLY as a step count, ----
// ---- since there's no calibration matrix converting pixels->steps  ----
// ---- anymore. X and Y each get independently-tunable gains so that ----
// ---- differing true steps-per-pixel ratios on the two axes can be  ----
// ---- absorbed into the gain rather than a shared calibration.      ----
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

    // --- Set exposure on camera ---
    FeaturePtr exposureFeature;
    VmbErrorType featErr = camera->GetFeatureByName("ExposureTimeAbs", exposureFeature);
    if (featErr != VmbErrorSuccess)
    {
        featErr = camera->GetFeatureByName("ExposureTime", exposureFeature);
        if (featErr != VmbErrorSuccess)
        {
            std::cout << "Could not find ExposureTime feature\n";
            camera->Close();
            system.Shutdown();
            return 1;
        }
    }

    if (exposureFeature->SetValue(exposureTime) != VmbErrorSuccess)
    {
        std::cout << "Failed to set exposure time\n";
        camera->Close();
        system.Shutdown();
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
        camera->Close();
        system.Shutdown();
        return 1;
    }
    if (camera->GetFeatureByName("Height", heightFeature) != VmbErrorSuccess)
    {
        std::cout << "Could not find Height feature\n";
        camera->Close();
        system.Shutdown();
        return 1;
    }

    if (widthFeature->SetValue((VmbInt64_t)width) != VmbErrorSuccess)
    {
        std::cout << "Failed to set Width\n";
        camera->Close();
        system.Shutdown();
        return 1;
    }
    if (heightFeature->SetValue((VmbInt64_t)height) != VmbErrorSuccess)
    {
        std::cout << "Failed to set Height\n";
        camera->Close();
        system.Shutdown();
        return 1;
    }


    // --- Connect to the Picomotor controller ---
    // 'address' is the controller's USB address (0-31), normally 1 unless
    // you've changed it. UsbDll.dll gets installed onto your system by
    // running USBDriverSetup64.msi (from the PicomotorApp package) -- it's
    // not a loose file that ships in the app folder. After running that
    // installer, search C:\Program Files\Newport\ for UsbDll.dll to find
    // its actual path (commonly under a "...\Newport USB Driver\Bin\" or
    // "...\Picomotor Application\Bin\" folder) and paste that path below
    // when prompted -- or just press Enter to try "UsbDll.dll" as-is if
    // you've copied it next to this .exe.
    int deviceAddress = 1;
    //std::cout << "Enter Picomotor 8742 USB address (default 1, press Enter to accept): ";
    //std::cin.ignore();
    //std::string addrInput;
    //std::getline(std::cin, addrInput);
    //if (!addrInput.empty()) deviceAddress = std::stoi(addrInput);

    std::string dllPath;
    //std::cout << "Path to UsbDll.dll (press Enter to use \"UsbDll.dll\" next to this exe): ";
    //std::getline(std::cin, dllPath);
    if (dllPath.empty()) dllPath = "UsbDll.dll";

    PicomotorController pico;
    if (!pico.connect(deviceAddress, dllPath))
    {
        std::cout << "Could not connect to Picomotor controller at address " << deviceAddress << "\n";
        camera->Close();
        system.Shutdown();
        return 1;
    }
    std::cout << "Connected to Picomotor controller.\n";

    // -------------------------------------------------------------
    // --- Ask the user for PER-AXIS PID gains, and for how far    ---
    // --- (in pixels) to move in X and Y. The move always starts  ---
    // --- from the frame center -- there's no calibration matrix  ---
    // --- and no separate "target A / target B" prompt anymore.   ---
    // -------------------------------------------------------------
    double frameCenterX = darkWidth / 2.0;
    double frameCenterY = darkHeight / 2.0;

    std::cout << "\n--- PID gains, X axis (axis 1) ---\n";
    double pidKpX = promptForDouble("  Kp (X)", DEFAULT_PID_KPX);
    double pidKiX = promptForDouble("  Ki (X)", DEFAULT_PID_KIX);
    double pidKdX = promptForDouble("  Kd (X)", DEFAULT_PID_KDX);

    std::cout << "\n--- PID gains, Y axis (axis 2) ---\n";
    double pidKpY = promptForDouble("  Kp (Y)", DEFAULT_PID_KPY);
    double pidKiY = promptForDouble("  Ki (Y)", DEFAULT_PID_KIY);
    double pidKdY = promptForDouble("  Kd (Y)", DEFAULT_PID_KDY);

    std::cout << "\n--- Move (pixels), starting from the frame center ("
              << frameCenterX << ", " << frameCenterY << ") ---\n";
    double deltaX = promptForDouble("  Move in X", 0.0);
    double deltaY = promptForDouble("  Move in Y", 0.0);

    std::cout << "\n--- Delay between target switches (seconds) ---\n";
    double switchDelaySeconds = promptForDouble("  Switch delay", DEFAULT_SWITCH_DELAY_SECONDS);

    // Target A = frame center (the fixed start position). Target B = the
    // user-requested end position. The loop still settles at A, then
    // switches to B, then back to A, etc., so the settle-timing/logging
    // behavior from before is unchanged -- only how A and B are derived
    // has changed.
    double targetX[2] = { frameCenterX, frameCenterX + deltaX };
    double targetY[2] = { frameCenterY, frameCenterY + deltaY };
    int currentTargetIdx = 0; // start by driving toward target A (frame center)

    std::cout << "\nUsing X gains: Kp=" << pidKpX << " Ki=" << pidKiX << " Kd=" << pidKdX << "\n";
    std::cout << "Using Y gains: Kp=" << pidKpY << " Ki=" << pidKiY << " Kd=" << pidKdY << "\n";
    std::cout << "Target A (start/center) = (" << targetX[0] << ", " << targetY[0] << ")   "
              << "Target B (center + move) = (" << targetX[1] << ", " << targetY[1] << ")\n";

    // start the continuous acquisition thread and queue up the buffers
    FrameBuffer frameBuffer;
    IFrameObserverPtr observer;
    std::vector<FramePtr> acquisitionFrames;

    if (!startContinuousAcquisition(camera, frameBuffer, observer, acquisitionFrames))
    {
        std::cout << "Failed to start continuous acquisition -- aborting.\n";
        pico.disconnect();
        camera->Close();
        system.Shutdown();
        return 1;
    }

    std::cout << "\nCamera + Picomotor configured. Starting closed-loop centering.\n";
    std::cout << "Press 'q' at any time to stop.\n\n";

    PIDController pidX(pidKpX, pidKiX, pidKdX, PID_INTEGRAL_LIMIT);
    PIDController pidY(pidKpY, pidKiY, pidKdY, PID_INTEGRAL_LIMIT);

    auto lastSaveTime = std::chrono::steady_clock::now();
    auto lastPidTime  = std::chrono::steady_clock::now();
    int savedFrameCount = 0;

    auto lastWarningTime = std::chrono::steady_clock::now();

    // --- Settle / ping-pong bookkeeping ---
    bool timingResettle = false;         // true once we've switched targets and are waiting to resettle
    auto targetSwitchTime = std::chrono::steady_clock::now(); // stamped whenever we switch targets
    int settleEventCount = 0;

    // CSV log of every iteration for later PID tuning
    std::ofstream logFile(LOGS_DIR + "/beam_position_log_" + std::to_string(deltaX) + "_" + std::to_string(deltaY) + ".csv");
    if (!logFile.is_open())
    {
        std::cout << "Warning: Could not open beam_position_log_" << deltaX << "_" << deltaY << ".csv for writing\n";
    }
    else
    {
        logFile << "iteration,targetIdx,targetX,targetY,offsetX,offsetY,sigmaX,sigmaY,step1,step2,moved,axis1DurationMs,axis2DurationMs\n";
    }

    // Separate log of each settle/switch event and how long resettling took
    // std::string settleLogFileName = LOGS_DIR + "/settle_events_log_KpX" + std::to_string(pidKpX)
    //                                 + "_KiX" + std::to_string(pidKiX) + "_KdX" + std::to_string(pidKdX)
    //                                 + "_KpY" + std::to_string(pidKpY) + "_KiY" + std::to_string(pidKiY)
    //                                 + "_KdY" + std::to_string(pidKdY) + ".csv";
    std::string settleLogFileName = LOGS_DIR + "/settle_events_log_" + std::to_string(deltaX) + "_" + std::to_string(deltaY) + ".csv";
    std::ofstream settleLogFile(settleLogFileName);
    if (!settleLogFile.is_open())
    {
        std::cout << "Warning: Could not open settle_events_log_" << deltaX << "_" << deltaY << ".csv for writing\n";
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
        unsigned char minIntensity, maxIntensity; // min/max pixel values in the frame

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
        for (int y = 0; y < (int)height; y++)
            for (int x = 0; x < (int)width; x++)
            {
                double val = corrected[y * width + x]; 
                sumX += x * val;
                sumY += y * val;
                sumIntensity += val;
            }

        if (sumIntensity == 0)
        {
            std::cout << "Frame is entirely zero intensity, skipping\n";
            continue;
        }

        double comX = sumX / sumIntensity;
        double comY = sumY / sumIntensity;
        int comXi = (int)std::round(comX); // ROUNDED COMX
        int comYi = (int)std::round(comY); // ROUNDED COMY
        
        // IF COM IT OUSIDE OF ROI, HOLD IT ON BOUNDARY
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

        // --- Possible-clipping check #1: sudden intensity jump --- // I don't think that this even makes sense, so not including now
        // Runs regardless of whether the Gaussian fit succeeds, since it
        // only needs the raw slices.
        // int jumpIdxRow = -1, jumpIdxCol = -1;
        // bool rowJump = hasSuddenIntensityJump(rowSlice, jumpIdxRow);
        // bool colJump = hasSuddenIntensityJump(colSlice, jumpIdxCol);
        // if (rowJump || colJump)
        // {
        //     std::cout << "WARNING: possible beam clipping -- sudden intensity jump detected";
        //     if (rowJump) std::cout << " in row slice near x=" << jumpIdxRow;
        //     if (colJump) std::cout << " in column slice near y=" << jumpIdxCol;
        //     std::cout << " (this could mean something upstream is clipping the beam)\n";
        // }

        double centerX, sigmaX, centerY, sigmaY;
        int ptsX, ptsY;
        bool fitXOk = fitGaussianLeastSquares(rowSlice, rowThreshold, centerX, sigmaX, ptsX);
        bool fitYOk = fitGaussianLeastSquares(colSlice, colThreshold, centerY, sigmaY, ptsY);


        //std::cout << "[Iter " << iteration << "] ";

        long step1 = 0, step2 = 0;
        bool moved = false;
        long axis1DurationMs = 0, axis2DurationMs = 0;

        double curTargetX = targetX[currentTargetIdx];
        double curTargetY = targetY[currentTargetIdx];
        int logTargetIdx = currentTargetIdx; // snapshot before any in-iteration switch

        if (fitXOk && fitYOk)
        {
            // --- Possible-clipping check #2: COM vs. Gaussian-fit center divergence ---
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

            double offsetX = centerX - curTargetX;
            double offsetY = centerY - curTargetY;
            // std::cout << "Beam center: (" << centerX << ", " << centerY << ")  "
            //            << "Offset: (" << offsetX << ", " << offsetY << ")  "
            //            << "sigma: (" << sigmaX << ", " << sigmaY << ")  ";

            if (std::abs(offsetX) < PIXEL_TOLERANCE && std::abs(offsetY) < PIXEL_TOLERANCE)
            {
                //std::cout << "within tolerance, holding.\n";
                pidX.reset();
                pidY.reset();

                // We've just settled at the current target. If this settle
                // was the result of a switch, this is the moment the beam
                // finished resettling -- log how long that took.
                if (timingResettle)
                {
                    double resettleSeconds = std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - targetSwitchTime).count();
                    settleEventCount++;
                    std::cout << "Resettled at target " << (currentTargetIdx == 0 ? "A" : "B")
                                << " (" << curTargetX << ", " << curTargetY << ") in "
                                << resettleSeconds << " s\n";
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
                double pidOutX = pidX.compute(offsetX, dt);
                double pidOutY = pidY.compute(offsetY, dt);
                double correctionPxX = pidOutX;
                double correctionPxY = pidOutY;

                // No calibration matrix anymore -- axis 1 drives X and
                // axis 2 drives Y directly, so the PID output (already
                // tuned per-axis above) is used AS the step count.
                double stepF1 = correctionPxX;
                double stepF2 = correctionPxY;

                step1 = (long)std::round(stepF1);
                step2 = (long)std::round(stepF2);

                step1 = std::max(-MAX_STEPS_PER_MOVE, std::min(MAX_STEPS_PER_MOVE, step1));
                step2 = std::max(-MAX_STEPS_PER_MOVE, std::min(MAX_STEPS_PER_MOVE, step2));

                // std::cout << "moving axis1=" << step1 << " axis2=" << step2 << "\n";

                std::chrono::steady_clock::time_point frameEndTime = std::chrono::steady_clock::now();
                auto frameDurationMs = std::chrono::duration<double, std::milli>(frameEndTime - frameStartTime).count();
                std::cout << "[Iter " << iteration << "] Pre movement done in " << frameDurationMs << " ms\n";

                if (std::abs(step1) >= std::abs(step2))
                {
                    step2 = 0;
                    std::cout << "[Iter " << iteration << "] Moving axis 1 first (larger move)\n";
                    std::chrono::steady_clock::time_point before_first_move = std::chrono::steady_clock::now();
                    long init_posX = pico.getPosition(1);
                    pico.relativeMove(1, step1);
                    pico.waitForMotionDone(1, MOTION_TIMEOUT_MS);
                    long final_posX = pico.getPosition(1);
                    std::chrono::steady_clock::time_point after_first_move = std::chrono::steady_clock::now();
                    long x_moved = final_posX - init_posX;
                    std::cout << "Axis 1 moved " << x_moved << " steps\n";
                    axis1DurationMs = std::chrono::duration_cast<std::chrono::milliseconds>(after_first_move - before_first_move).count();
                    std::cout << "Axis 1 move took " << axis1DurationMs << " ms\n";
                    moved = true;
                }
                else
                {
                    step1 = 0;
                    std::chrono::steady_clock::time_point before_second_move = std::chrono::steady_clock::now();
                    long init_posY = pico.getPosition(2);
                    pico.relativeMove(2, step2);
                    pico.waitForMotionDone(2, MOTION_TIMEOUT_MS);
                    long final_posY = pico.getPosition(2);
                    std::chrono::steady_clock::time_point after_second_move = std::chrono::steady_clock::now();
                    long y_moved = final_posY - init_posY;
                    std::cout << "Axis 2 moved " << y_moved << " steps\n";
                    axis2DurationMs = std::chrono::duration_cast<std::chrono::milliseconds>(after_second_move - before_second_move).count();
                    std::cout << "Axis 2 move took " << axis2DurationMs << " ms\n";
                    moved = true;
                }
            }

            logFile << iteration << "," << logTargetIdx << "," << curTargetX << "," << curTargetY << ","
                     << offsetX << "," << offsetY << ","
                     << sigmaX << "," << sigmaY << "," << step1 << "," << step2 << ","
                     << (moved ? 1 : 0) << "," << axis1DurationMs << "," << axis2DurationMs << "\n";
        }
        else
        {
            std::cout << "Fit failed this iteration (COM: " << comX << ", " << comY << ")\n";
            logFile << iteration << "," << logTargetIdx << "," << curTargetX << "," << curTargetY
                     << ",,,,,,,0,0,0" << "\n";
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
            lastSaveTime = now;
        }
    }

    std::cout << "\nLoop ended. Saved " << savedFrameCount << " frames to " << FRAMES_DIR << "\n";
    std::cout << "Recorded " << settleEventCount << " resettle event(s) in "
              << settleLogFileName << "\n";
    
    stopContinuousAcquisition(camera, acquisitionFrames);

    logFile.close();
    settleLogFile.close();
    pico.disconnect();
    camera->Close();
    system.Shutdown();

    return 0;
}