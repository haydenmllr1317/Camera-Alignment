#define NOMINMAX
#include <iostream>
#include <cmath>
#include <vector>
#include <VimbaCPP/Include/VimbaCPP.h>

using namespace AVT::VmbAPI;

bool fitGaussian1D(const std::vector<double>& intensities, double& center, double& sigma)
{
    int peakIdx = 0;
    double peakVal = intensities[0];
    for (size_t i = 1; i < intensities.size(); i++)
    {
        if (intensities[i] > peakVal)
        {
            peakVal = intensities[i];
            peakIdx = (int)i;
        }
    }

    if (peakIdx <= 0 || peakIdx >= (int)intensities.size() - 1)
        return false;

    double yLeft   = intensities[peakIdx - 1];
    double yCenter = intensities[peakIdx];
    double yRight  = intensities[peakIdx + 1];

    if (yLeft <= 0 || yCenter <= 0 || yRight <= 0)
        return false;

    double lnLeft   = std::log(yLeft);
    double lnCenter = std::log(yCenter);
    double lnRight  = std::log(yRight);

    double denom = lnLeft - 2.0 * lnCenter + lnRight;
    if (denom == 0)
        return false;

    double offset = 0.5 * (lnLeft - lnRight) / denom;
    center = peakIdx + offset;

    double curvature = denom;
    sigma = std::sqrt(-1.0 / (2.0 * curvature));

    return true;
}

// Prints values around a given index, e.g. peak +/- window
void printSliceAroundPeak(const std::string& label, const std::vector<double>& slice, int peakIdx, int window)
{
    std::cout << "\n--- " << label << " slice around peak (index " << peakIdx << ") ---\n";
    int start = std::max(0, peakIdx - window);
    int end = std::min((int)slice.size() - 1, peakIdx + window);

    for (int i = start; i <= end; i++)
    {
        std::cout << "  [" << i << "] = " << slice[i];
        if (i == peakIdx) std::cout << "   <-- peak";
        std::cout << "\n";
    }
}

// Finds the peak index in a slice
int findPeakIndex(const std::vector<double>& slice)
{
    int peakIdx = 0;
    double peakVal = slice[0];
    for (size_t i = 1; i < slice.size(); i++)
    {
        if (slice[i] > peakVal)
        {
            peakVal = slice[i];
            peakIdx = (int)i;
        }
    }
    return peakIdx;
}

int main()
{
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

    std::cout << "Opened camera\n";

    FeaturePtr widthFeature;
    FeaturePtr heightFeature;
    camera->GetFeatureByName("Width", widthFeature);
    camera->GetFeatureByName("Height", heightFeature);

    VmbInt64_t width;
    VmbInt64_t height;
    widthFeature->GetValue(width);
    heightFeature->GetValue(height);

    std::cout << "Resolution: " << width << " x " << height << "\n";

    FramePtr frame;
    VmbErrorType err = camera->AcquireSingleImage(frame, 5000);

    if (err != VmbErrorSuccess)
    {
        std::cout << "Frame acquisition failed, error code: " << err << "\n";
        camera->Close();
        system.Shutdown();
        return 1;
    }

    VmbFrameStatusType status;
    frame->GetReceiveStatus(status);
    if (status != VmbFrameStatusComplete)
    {
        std::cout << "Incomplete frame received\n";
        camera->Close();
        system.Shutdown();
        return 1;
    }

    VmbPixelFormatType pixelFormat;
    frame->GetPixelFormat(pixelFormat);

    VmbUchar_t* pBuffer = nullptr;
    frame->GetImage(pBuffer);

    VmbUint32_t frameWidth, frameHeight;
    frame->GetWidth(frameWidth);
    frame->GetHeight(frameHeight);

    if (pixelFormat != VmbPixelFormatMono8)
    {
        std::cout << "Non-Mono8 format detected — this script currently only handles Mono8\n";
        camera->Close();
        system.Shutdown();
        return 1;
    }

    // --- Whole-frame diagnostics ---
    double sumX = 0, sumY = 0, sumIntensity = 0;
    VmbUint8_t minVal = 255, maxVal = 0;
    long saturatedCount = 0; // pixels at 255
    long zeroCount = 0;      // pixels at 0
    long totalPixels = (long)frameWidth * (long)frameHeight;

    for (VmbUint32_t y = 0; y < frameHeight; y++)
    {
        for (VmbUint32_t x = 0; x < frameWidth; x++)
        {
            VmbUchar_t raw = pBuffer[y * frameWidth + x];
            double val = (double)raw;

            sumX += x * val;
            sumY += y * val;
            sumIntensity += val;

            if (raw < minVal) minVal = raw;
            if (raw > maxVal) maxVal = raw;
            if (raw == 255) saturatedCount++;
            if (raw == 0) zeroCount++;
        }
    }

    double meanIntensity = sumIntensity / totalPixels;

    std::cout << "\n--- Frame-wide diagnostics ---\n";
    std::cout << "Min pixel value: " << (int)minVal << "\n";
    std::cout << "Max pixel value: " << (int)maxVal << "\n";
    std::cout << "Mean pixel value: " << meanIntensity << "\n";
    std::cout << "Saturated pixels (=255): " << saturatedCount
               << " (" << (100.0 * saturatedCount / totalPixels) << "%)\n";
    std::cout << "Zero pixels (=0): " << zeroCount
               << " (" << (100.0 * zeroCount / totalPixels) << "%)\n";

    if (sumIntensity == 0)
    {
        std::cout << "Frame is entirely zero intensity — cannot compute COM\n";
        camera->Close();
        system.Shutdown();
        return 1;
    }

    double comX = sumX / sumIntensity;
    double comY = sumY / sumIntensity;

    std::cout << "\nCenter of Mass: (x=" << comX << ", y=" << comY << ")\n";

    int comXi = (int)std::round(comX);
    int comYi = (int)std::round(comY);

    // --- Slices through COM ---
    std::vector<double> rowSlice; // along X, at COM's Y
    for (VmbUint32_t x = 0; x < frameWidth; x++)
        rowSlice.push_back((double)pBuffer[comYi * frameWidth + x]);

    std::vector<double> colSlice; // along Y, at COM's X
    for (VmbUint32_t y = 0; y < frameHeight; y++)
        colSlice.push_back((double)pBuffer[y * frameWidth + comXi]);

    // --- Diagnostics: peak location and values within each slice ---
    int rowPeakIdx = findPeakIndex(rowSlice);
    int colPeakIdx = findPeakIndex(colSlice);

    std::cout << "\nRow slice (through COM y=" << comYi << "): peak at x="
               << rowPeakIdx << ", value=" << rowSlice[rowPeakIdx] << "\n";
    std::cout << "Column slice (through COM x=" << comXi << "): peak at y="
               << colPeakIdx << ", value=" << colSlice[colPeakIdx] << "\n";

    printSliceAroundPeak("Row (X)", rowSlice, rowPeakIdx, 20);
    printSliceAroundPeak("Column (Y)", colSlice, colPeakIdx, 20);

    // --- Gaussian fits ---
    double centerX, sigmaX;
    double centerY, sigmaY;

    bool fitXOk = fitGaussian1D(rowSlice, centerX, sigmaX);
    bool fitYOk = fitGaussian1D(colSlice, centerY, sigmaY);

    std::cout << "\n--- Fit results ---\n";
    if (fitXOk)
        std::cout << "Gaussian fit (X): center=" << centerX << ", sigma=" << sigmaX << "\n";
    else
        std::cout << "Gaussian fit (X) failed\n";

    if (fitYOk)
        std::cout << "Gaussian fit (Y): center=" << centerY << ", sigma=" << sigmaY << "\n";
    else
        std::cout << "Gaussian fit (Y) failed\n";

    camera->Close();
    system.Shutdown();

    return 0;
}