 #define NOMINMAX
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <cmath>
#include <chrono>
#include <thread>
#include <conio.h>   // _kbhit(), _getch() -- Windows only
#include <VimbaCPP/Include/VimbaCPP.h>

using namespace AVT::VmbAPI;

const int MAX_ITERATIONS = 10000; // safety backstop

// --- Capture a frame into a buffer ---
bool captureFrame(CameraPtr camera, VmbUint32_t& outWidth, VmbUint32_t& outHeight,
                   std::vector<unsigned char>& outBuffer)
{
    FramePtr frame;
    VmbErrorType err = camera->AcquireSingleImage(frame, 5000);
    if (err != VmbErrorSuccess)
    {
        std::cout << "Frame acquisition failed, error code: " << err << "\n";
        return false;
    }

    VmbFrameStatusType status;
    frame->GetReceiveStatus(status);
    if (status != VmbFrameStatusComplete)
    {
        std::cout << "Incomplete frame received\n";
        return false;
    }

    VmbPixelFormatType pixelFormat;
    frame->GetPixelFormat(pixelFormat);
    if (pixelFormat != VmbPixelFormatMono8)
    {
        std::cout << "Non-Mono8 format detected\n";
        return false;
    }

    VmbUchar_t* pBuffer = nullptr;
    frame->GetImage(pBuffer);

    frame->GetWidth(outWidth);
    frame->GetHeight(outHeight);

    size_t totalPixels = (size_t)outWidth * (size_t)outHeight;
    outBuffer.assign(pBuffer, pBuffer + totalPixels);

    return true;
}

bool savePGM(const std::string& filename, const std::vector<unsigned char>& buffer,
             int width, int height)
{
    std::ofstream file(filename, std::ios::binary);
    if (!file.is_open()) return false;
    file << "P5\n" << width << " " << height << "\n255\n";
    file.write(reinterpret_cast<const char*>(buffer.data()), buffer.size());
    file.close();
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

// Reads Key=Value pairs from Step 1's output file
bool loadParams(const std::string& filename, double& exposureTime, double& gain, bool& hasGain)
{
    std::ifstream file(filename);
    if (!file.is_open()) return false;

    std::string line;
    bool foundExposure = false;
    hasGain = false;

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
            else if (key == "Gain")
            {
                gain = std::stod(valueStr);
                hasGain = true;
            }
        }
    }

    return foundExposure;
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

bool fitGaussianLeastSquares(const std::vector<double>& slice, double noiseThreshold,
                              double& center, double& sigma, int& pointsUsed)
{
    double Sx0=0, Sx1=0, Sx2=0, Sx3=0, Sx4=0, Sy0=0, Sy1=0, Sy2=0;
    pointsUsed = 0;

    for (size_t i = 0; i < slice.size(); i++)
    {
        double val = slice[i];
        if (val <= noiseThreshold) continue;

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

int findPeakIndex(const std::vector<double>& slice)
{
    int peakIdx = 0;
    double peakVal = slice[0];
    for (size_t i = 1; i < slice.size(); i++)
        if (slice[i] > peakVal) { peakVal = slice[i]; peakIdx = (int)i; }
    return peakIdx;
}

int main()
{
    // --- Load exposure/gain params ---
    double exposureTime, gainValue;
    bool hasGain;
    if (!loadParams("final_exposure_params.txt", exposureTime, gainValue, hasGain))
    {
        std::cout << "Failed to load exposure parameters. Run Step 1 first.\n";
        return 1;
    }
    std::cout << "Loaded exposure=" << exposureTime;
    if (hasGain) std::cout << ", gain=" << gainValue;
    std::cout << "\n";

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

    FeaturePtr exposureFeature;
    if (camera->GetFeatureByName("ExposureTimeAbs", exposureFeature) != VmbErrorSuccess)
        camera->GetFeatureByName("ExposureTime", exposureFeature);
    exposureFeature->SetValue(exposureTime);

    if (hasGain)
    {
        FeaturePtr gainFeature;
        if (camera->GetFeatureByName("Gain", gainFeature) == VmbErrorSuccess)
            gainFeature->SetValue(gainValue);
    }

    std::cout << "Camera configured. Starting live loop.\n";
    std::cout << "Press 'q' at any time to stop.\n\n";

    double frameCenterX = darkWidth / 2.0;
    double frameCenterY = darkHeight / 2.0;

    auto lastSaveTime = std::chrono::steady_clock::now();
    int savedFrameCount = 0;

    for (int iteration = 1; iteration <= MAX_ITERATIONS; iteration++)
    {
        // Non-blocking check for 'q' keypress
        if (_kbhit())
        {
            char ch = _getch();
            if (ch == 'q' || ch == 'Q')
            {
                std::cout << "\n'q' pressed — stopping loop.\n";
                break;
            }
        }

        VmbUint32_t width, height;
        std::vector<unsigned char> signalBuffer;

        if (!captureFrame(camera, width, height, signalBuffer))
        {
            std::cout << "Capture failed, skipping this iteration\n";
            continue;
        }

        if ((int)width != darkWidth || (int)height != darkHeight)
        {
            std::cout << "Frame size mismatch with dark frame, skipping\n";
            continue;
        }

        // --- Subtract dark frame ---
        std::vector<unsigned char> corrected(signalBuffer.size());
        for (size_t i = 0; i < signalBuffer.size(); i++)
        {
            int diff = (int)signalBuffer[i] - (int)darkBuffer[i];
            if (diff < 0) diff = 0;
            corrected[i] = (unsigned char)diff;
        }

        // --- COM ---
        double sumX = 0, sumY = 0, sumIntensity = 0;
        for (int y = 0; y < (int)height; y++)
        {
            for (int x = 0; x < (int)width; x++)
            {
                double val = corrected[y * width + x];
                sumX += x * val;
                sumY += y * val;
                sumIntensity += val;
            }
        }

        if (sumIntensity == 0)
        {
            std::cout << "Frame is entirely zero intensity, skipping\n";
            continue;
        }

        double comX = sumX / sumIntensity;
        double comY = sumY / sumIntensity;

        int comXi = (int)std::round(comX);
        int comYi = (int)std::round(comY);

        // --- Slices through COM ---
        std::vector<double> rowSlice, colSlice;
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

        // --- Compute offset from frame center ---
        std::cout << "[Iter " << iteration << "] ";

        if (fitXOk && fitYOk)
        {
            double offsetX = centerX - frameCenterX;
            double offsetY = centerY - frameCenterY;
            std::cout << "Beam center: (" << centerX << ", " << centerY << ")  "
                       << "Offset from frame center: (" << offsetX << ", " << offsetY << ")  "
                       << "sigma: (" << sigmaX << ", " << sigmaY << ")\n";
        }
        else
        {
            std::cout << "Fit failed this iteration (COM: " << comX << ", " << comY << ")\n";
        }

        // --- Save a frame once per second ---
        auto now = std::chrono::steady_clock::now();
        double secondsSinceLastSave = std::chrono::duration<double>(now - lastSaveTime).count();

        if (secondsSinceLastSave >= 1.0)
        {
            savedFrameCount++;
            char filename[64];
            snprintf(filename, sizeof(filename), "live_frame_%04d.pgm", savedFrameCount);
            savePGM(filename, corrected, width, height);
            lastSaveTime = now;
        }
    }

    std::cout << "\nLoop ended. Saved " << savedFrameCount << " frames.\n";

    camera->Close();
    system.Shutdown();

    return 0;
}