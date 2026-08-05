#pragma once

#include <string>
#include <vector>
#include <mutex>
#include <condition_variable>
#include <VimbaCPP/Include/VimbaCPP.h>

using namespace AVT::VmbAPI;

struct FrameBuffer
{
    std::mutex mutex;
    std::condition_variable cv;
    bool hasNewFrame = false;
    VmbUint32_t width = 0;
    VmbUint32_t height = 0;
    std::vector<unsigned char> data;
};

bool savePGM(const std::string& filename, const std::vector<VmbUchar_t>& buffer,
             VmbUint32_t width, VmbUint32_t height);

bool loadParams(const std::string& filename, double& exposureTime, int& outWidth, int& outHeight);

// 6-param version with intensity tracking
bool captureFrame(CameraPtr camera, VmbUint32_t& outWidth, VmbUint32_t& outHeight,
                   std::vector<VmbUchar_t>& outBuffer, VmbUchar_t& outMin, VmbUchar_t& outMax,
                   std::string* outFailureReason = nullptr);

bool loadPGM(const std::string& filename, std::vector<unsigned char>& buffer,
             int& width, int& height);

bool solve3x3(double A[3][3], double b[3], double x[3]);

bool fitGaussianLeastSquares(const std::vector<double>& slice, double noiseThreshold,
                              double& center, double& sigma, int& pointsUsed);

int findPeakIndex(const std::vector<double>& slice);

bool startContinuousAcquisition(CameraPtr camera, FrameBuffer& frameBuffer,
                                IFrameObserverPtr& outObserver,
                                std::vector<FramePtr>& outFrames);

void stopContinuousAcquisition(CameraPtr camera, std::vector<FramePtr>& frames);

bool getLatestFrame(FrameBuffer& frameBuffer, VmbUint32_t& outWidth, VmbUint32_t& outHeight,
                    std::vector<unsigned char>& outBuffer, int timeoutMs = 100);