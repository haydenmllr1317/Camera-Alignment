#include <iostream>
#include "utils.h"
#include <VimbaCPP/Include/VimbaCPP.h>
#include <fstream>
#include <sstream>
#include <chrono>
#include <mutex>
#include <condition_variable>


using namespace AVT::VmbAPI;

const int NUM_ACQUISITION_BUFFERS = 5;

class ContinuousFrameObserver : virtual public IFrameObserver
{
public:
    ContinuousFrameObserver(CameraPtr pCamera, FrameBuffer* pBuffer)
    : IFrameObserver(pCamera), m_pBuffer(pBuffer) {}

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
        }

        m_pCamera->QueueFrame(pFrame);
    }

private:
    FrameBuffer* m_pBuffer;
};

bool savePGM(const std::string& filename, const std::vector<VmbUchar_t>& buffer,
             VmbUint32_t width, VmbUint32_t height)
{
    std::ofstream file(filename, std::ios::binary);
    if (!file.is_open())
    {
        std::cout << "Failed to open file for writing: " << filename << "\n";
        return false;
    }

    file << "P5\n" << width << " " << height << "\n255\n";
    file.write(reinterpret_cast<const char*>(buffer.data()), buffer.size());
    file.close();
    return true;
}

// Read in params from .txt file
bool loadParams(const std::string& filename, double& exposureTime, int& outWidth, int& outHeight)
{
    outWidth = 0;   // initialize to defaults
    outHeight = 0;
    
    std::ifstream file(filename);
    if (!file.is_open())
    {
        std::cout << "Could not open " << filename << "\n";
        return false;
    }

    std::string line;
    bool foundExposure = false;
    bool foundWidth = false;
    bool foundHeight = false;
    
    while (std::getline(file, line))
    {
        std::istringstream iss(line);
        std::string key, valueStr;
        if (std::getline(iss, key, '=') && std::getline(iss, valueStr))
        {
            if (key == "ExposureTime")
            {
                exposureTime = std::stod(valueStr);
                foundExposure = true;
            }
            if (key == "Width")
            {
                outWidth = std::stoi(valueStr);
                foundWidth = true;
            }
            if (key == "Height")
            {
                outHeight = std::stoi(valueStr);
                foundHeight = true;
            }
        }
    }

    return foundExposure && foundWidth && foundHeight;
}

bool captureFrame(CameraPtr camera, VmbUint32_t& outWidth, VmbUint32_t& outHeight,
                   std::vector<VmbUchar_t>& outBuffer, VmbUchar_t& outMin, VmbUchar_t& outMax,
                   std::string* outFailureReason)
{
    if (outFailureReason) outFailureReason->clear();

    FramePtr frame; // Create a frame object
    std::chrono::steady_clock::time_point before_capture = std::chrono::steady_clock::now();
    VmbErrorType err = camera->AcquireSingleImage(frame, 5000); // Acquire a single image with a timeout of 5000 ms
    if (err != VmbErrorSuccess)
    {
        if (outFailureReason)
            *outFailureReason = "AcquireSingleImage failed, error code: " + std::to_string((int)err);
        std::cout << "Frame acquisition failed, error code: " << err << "\n";
        return false;
    }
    std::chrono::steady_clock::time_point after_capture = std::chrono::steady_clock::now();
    auto captureDuration = std::chrono::duration_cast<std::chrono::milliseconds>(after_capture - before_capture).count();
    std::cout << "Frame capture took " << captureDuration << " ms\n";

    VmbFrameStatusType status; 
    frame->GetReceiveStatus(status); // Check the status of the received frame
    if (status != VmbFrameStatusComplete)
    {
        if (outFailureReason)
            *outFailureReason = "Incomplete frame status: " + std::to_string((int)status);
        std::cout << "Incomplete frame received\n";
        return false;
    }

    VmbPixelFormatType pixelFormat; // Get the pixel format of the frame
    frame->GetPixelFormat(pixelFormat);
    if (pixelFormat != VmbPixelFormatMono8)
    {
        if (outFailureReason)
            *outFailureReason = "Unsupported pixel format: " + std::to_string((int)pixelFormat) + " (expected Mono8)";
        std::cout << "Non-Mono8 format detected — this script currently only handles Mono8\n";
        return false;
    }

    VmbUchar_t* pBuffer = nullptr; // Pointer to the image buffer
    VmbErrorType imgErr = frame->GetImage(pBuffer); // Get the image buffer from the frame
    if (imgErr != VmbErrorSuccess || pBuffer == nullptr)
    {
        if (outFailureReason)
            *outFailureReason = "Failed to get image buffer, error code: " + std::to_string((int)imgErr);
        std::cout << "Failed to get image buffer from frame\n";
        return false;
    }

    frame->GetWidth(outWidth); // Get the width of the frame
    frame->GetHeight(outHeight); // Get the height of the frame

    size_t totalPixels = (size_t)outWidth * (size_t)outHeight;
    outBuffer.assign(pBuffer, pBuffer + totalPixels); // Assigns the outputBuffer pointer to point to the image data (each pixel is a byte)

    outMin = 255;
    outMax = 0;
    for (size_t i = 0; i < totalPixels; i++)
    {
        if (outBuffer[i] < outMin) outMin = outBuffer[i];
        if (outBuffer[i] > outMax) outMax = outBuffer[i];
    }

    return true;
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
                    std::vector<unsigned char>& outBuffer, int timeoutMs)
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

