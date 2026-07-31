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

void ensureDirectories()
{
    fs::create_directories(FRAMES_DIR);
    fs::create_directories(LOGS_DIR);
}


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

int reliability_check()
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


    double frameCenterX = darkWidth / 2.0;
    double frameCenterY = darkHeight / 2.0;

    // start the continuous acquisition thread and queue up the buffers
    FrameBuffer frameBuffer;
    IFrameObserverPtr observer;
    std::vector<FramePtr> acquisitionFrames;

    if (!startContinuousAcquisition(camera, frameBuffer, observer, acquisitionFrames))
    {
        std::cout << "Failed to start continuous acquisition -- aborting.\n";
        camera->Close();
        system.Shutdown();
        return 1;
    }

    std::cout << "\nCamera configured. Starting reliability check.\n";
    std::cout << "Press 'q' at any time to stop.\n\n";

    auto lastSaveTime = std::chrono::steady_clock::now();
    int savedFrameCount = 0;


    // Separate log of each settle/switch event and how long resettling took
    std::string LogFileName = LOGS_DIR + "/events_log_Kp" + ".csv";
    std::ofstream LogFile(LogFileName);
    if (!LogFile.is_open())
    {
        std::cout << "Warning: Could not open events_log.csv for writing\n";
    }
    else
    {
        LogFile << "event,centerX, centerY, sigmaX, sigmaY\n";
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

        std::cout << "Waiting 100ms... \n";
        std::this_thread::sleep_for(std::chrono::milliseconds(100));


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

        double centerX, sigmaX, centerY, sigmaY;
        int ptsX, ptsY;
        bool fitXOk = fitGaussianLeastSquares(rowSlice, rowThreshold, centerX, sigmaX, ptsX);
        bool fitYOk = fitGaussianLeastSquares(colSlice, colThreshold, centerY, sigmaY, ptsY);


        if (fitXOk && fitYOk)
        {

            LogFile << iteration << "," << centerX << "," << centerY << "," << sigmaX << "," << sigmaY << "\n";
            auto now = std::chrono::steady_clock::now();
        }
        else
        {
            std::cout << "Fit failed this iteration (COM: " << comX << ", " << comY << ")\n";
        }


        // --- Save a frame once per second, into its own folder ---
        auto now_newest = std::chrono::steady_clock::now();
        double secondsSinceLastSave = std::chrono::duration<double>(now_newest - lastSaveTime).count();
        if (secondsSinceLastSave >= 1.0)
        {
            savedFrameCount++;
            char filename[64];
            snprintf(filename, sizeof(filename), "live_frame_%04d.pgm", savedFrameCount);
            savePGM(FRAMES_DIR + "/" + filename, corrected, width, height);
            lastSaveTime = now_newest;
        }
    }

    std::cout << "\nLoop ended. Saved " << savedFrameCount << " frames to " << FRAMES_DIR << "\n";
    std::cout << "Recorded event(s) in " << (LOGS_DIR + "/settle_events_log.csv") << "\n";
    
    stopContinuousAcquisition(camera, acquisitionFrames);

    LogFile.close();
    camera->Close();
    system.Shutdown();

    return 0;
}