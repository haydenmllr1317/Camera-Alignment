#define NOMINMAX
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <limits>
#include <VimbaCPP/Include/VimbaCPP.h>
#include "dark_frame.h"
#include "utils.h"

using namespace AVT::VmbAPI;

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


int darkFrame()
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

    // --- Load exposure, width, height values from Step 1's output ---
    double exposureTime;
    int width, height;
    if (!loadParams("calibration_params.txt", exposureTime, width, height))
    {
        std::cout << "Failed to load exposure parameters. Run Step 1 first.\n";
        camera->Close();
        system.Shutdown();
        return 1;
    }

    std::cout << "Loaded exposure time: " << exposureTime << "\n";
    std::cout << "Loaded frame dimensions: " << width << " x " << height << "\n";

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

    // --- Capture dark frame ---
    std::cout << "\n>>> Block the light source now, then press Enter to capture the dark frame...";
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n'); // clears buffer so old \n isn't interpreted as Enter
    std::cin.get();

    VmbUint32_t uWidth = (VmbUint32_t)width, uHeight = (VmbUint32_t)height;
    std::vector<VmbUchar_t> darkBuffer;
    VmbUchar_t darkMin, darkMax;

    if (!captureFrame(camera, uWidth, uHeight, darkBuffer, darkMin, darkMax))
    {
        std::cout << "Dark frame capture failed\n";
        camera->Close();
        system.Shutdown();
        return 1;
    }

    std::cout << "Dark frame captured (" << uWidth << " x " << uHeight << ")\n";
    savePGM("dark_frame.pgm", darkBuffer, uWidth, uHeight);
    std::cout << "Saved dark_frame.pgm\n";

    // --- Capture signal frame ---
    std::cout << "\n>>> Restore the light source now, then press Enter to capture the signal frame...";
    std::cin.get();

    std::vector<VmbUchar_t> signalBuffer;
    VmbUchar_t signalMin, signalMax;

    if (!captureFrame(camera, uWidth, uHeight, signalBuffer, signalMin, signalMax))
    {
        std::cout << "Signal frame capture failed\n";
        camera->Close();
        system.Shutdown();
        return 1;
    }

    if (uWidth != (VmbUint32_t)width || uHeight != (VmbUint32_t)height)
    {
        std::cout << "Warning: signal frame dimensions differ from dark frame — cannot subtract safely\n";
        camera->Close();
        system.Shutdown();
        return 1;
    }

    std::cout << "Signal frame captured\n";
    savePGM("signal_frame.pgm", signalBuffer, uWidth, uHeight);
    std::cout << "Saved signal_frame.pgm\n";

    // --- Subtract ---
    std::vector<VmbUchar_t> correctedBuffer(signalBuffer.size());
    for (size_t i = 0; i < signalBuffer.size(); i++)
    {
        int diff = (int)signalBuffer[i] - (int)darkBuffer[i];
        if (diff < 0) diff = 0;
        correctedBuffer[i] = (VmbUchar_t)diff;
    }

    savePGM("corrected_frame.pgm", correctedBuffer, uWidth, uHeight);
    std::cout << "Saved corrected_frame.pgm (signal - dark)\n";

    // --- Quick diagnostic comparison ---
    VmbUchar_t correctedMax = 0;
    double darkMean = 0, signalMean = 0, correctedMean = 0;

    for (size_t i = 0; i < signalBuffer.size(); i++)
    {
        if (correctedBuffer[i] > correctedMax) correctedMax = correctedBuffer[i];

        darkMean += darkBuffer[i];
        signalMean += signalBuffer[i];
        correctedMean += correctedBuffer[i];
    }

    size_t total = signalBuffer.size();
    darkMean /= total;
    signalMean /= total;
    correctedMean /= total;

    std::cout << "\n--- Comparison ---\n";
    std::cout << "Dark frame:      max=" << (int)darkMax << ", mean=" << darkMean << "\n";
    std::cout << "Signal frame:    max=" << (int)signalMax << ", mean=" << signalMean << "\n";
    std::cout << "Corrected frame: max=" << (int)correctedMax << ", mean=" << correctedMean << "\n";

    camera->Close();
    system.Shutdown();

    return 0;
}