#define NOMINMAX
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <thread>
#include <filesystem>
#include <conio.h>    // _kbhit(), _getch() -- Windows only
#include <windows.h>  // serial port I/O for the Picomotor -- Windows only
#include <VimbaCPP/Include/VimbaCPP.h>
#include "reliability_check.h"
#include "utils.h"
#include <mutex>

using namespace AVT::VmbAPI;
namespace fs = std::filesystem;

const int MAX_ITERATIONS = 10000; // safety backstop

// ---------------------------------------------------------------------
// Output folder layout
// ---------------------------------------------------------------------
const std::string FRAMES_DIR = "reliability_output/frames";
const std::string LOGS_DIR   = "reliability_output/logs";

void ensureReliabilityDirectories()
{
    fs::create_directories(FRAMES_DIR);
    fs::create_directories(LOGS_DIR);
}


// Clamps 'requested' into the feature's valid [min, max] range and snaps
// it down to the nearest allowed increment (some cameras only accept
// offsets/sizes that are a multiple of a step, e.g. 2px or 4px).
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

int reliability_check()
{
    ensureReliabilityDirectories();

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

    // Cleanup helper for the various failure points below, so each early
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
    // Ensure offset starts at 0,0 before resizing, so Width/Height aren't
    // constrained by a leftover offset from a previous run.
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

    // Keep the requested ROI centered within the camera's maximum ROI, so
    // the measured beam center is relative to the middle of the sensor
    // rather than whatever offset the camera happened to power on with.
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

    // start the continuous acquisition thread and queue up the buffers
    FrameBuffer frameBuffer;
    IFrameObserverPtr observer;
    std::vector<FramePtr> acquisitionFrames;

    if (!startContinuousAcquisition(camera, frameBuffer, observer, acquisitionFrames))
    {
        std::cout << "Failed to start continuous acquisition -- aborting.\n";
        closeCameraAndShutdown();
        return 1;
    }

    std::cout << "\nCamera configured. Starting reliability check.\n";
    std::cout << "Press 'q' at any time to stop.\n\n";

    auto lastSaveTime = std::chrono::steady_clock::now();
    int savedFrameCount = 0;

    // CSV log of beam position/size for every successfully-fit frame
    std::string logFileName = LOGS_DIR + "/beam_position_log.csv";
    std::ofstream logFile(logFileName);
    if (!logFile.is_open())
    {
        std::cout << "Warning: Could not open " << logFileName << " for writing\n";
    }
    else
    {
        logFile << "iteration,centerX,centerY,sigmaX,sigmaY\n";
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

        std::this_thread::sleep_for(std::chrono::milliseconds(100));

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

        if (fitXOk && fitYOk)
        {
            logFile << iteration << "," << centerX << "," << centerY << "," << sigmaX << "," << sigmaY << "\n";
        }
        else
        {
            std::cout << "Fit failed this iteration (COM: " << comX << ", " << comY << ")\n";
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
    std::cout << "Recorded beam position log in " << logFileName << "\n";

    logFile.close();
    stopContinuousAcquisition(camera, acquisitionFrames);
    closeCameraAndShutdown();

    return 0;
}