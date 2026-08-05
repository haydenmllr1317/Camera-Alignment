#define NOMINMAX
#include <iostream>
#include <fstream>
#include <algorithm>
#include <chrono>
#include <thread>
#include <VimbaCPP/Include/VimbaCPP.h>
#include "calibrate.h"
#include "runtime_config.h"
#include "utils.h"

using namespace AVT::VmbAPI;

// const double MIN_EXPOSURE_TIME = 44.209;
const double start_exposure = 300;

const int SATURATION_TARGET_LOW = 200;
const int SATURATION_TARGET_HIGH = 235;
const int SATURATION_MAX_VALUE = 255; // hard ceiling for Mono8
const int MAX_EXPOSURE_SEARCH_ITERATIONS = 50;



// GigE/USB3 Vision cameras generally only accept Width/Height/Offset values
// within a [min,max] range and at fixed step increments (e.g. multiples of
// 4 or 8) -- an arbitrary user-typed value can get rejected outright. This
// rounds a requested value down to the nearest value the camera will accept.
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

// Some cameras can remain in a stale acquisition state between runs.
// Reset to a known single-frame-friendly state before snapshot capture.
static void resetAcquisitionState(CameraPtr camera)
{
    FeaturePtr acquisitionStopFeature;
    if (camera->GetFeatureByName("AcquisitionStop", acquisitionStopFeature) == VmbErrorSuccess)
        acquisitionStopFeature->RunCommand();

    FeaturePtr acquisitionAbortFeature;
    if (camera->GetFeatureByName("AcquisitionAbort", acquisitionAbortFeature) == VmbErrorSuccess)
        acquisitionAbortFeature->RunCommand();

    FeaturePtr acquisitionModeFeature;
    if (camera->GetFeatureByName("AcquisitionMode", acquisitionModeFeature) == VmbErrorSuccess)
    {
        if (acquisitionModeFeature->SetValue("SingleFrame") != VmbErrorSuccess)
        {
            // Not all models expose SingleFrame; Continuous is a safe fallback.
            acquisitionModeFeature->SetValue("Continuous");
        }
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(100));
}

static bool tryGetFeatureDouble(CameraPtr camera, const char* featureName, double& outValue)
{
    FeaturePtr feature;
    if (camera->GetFeatureByName(featureName, feature) != VmbErrorSuccess)
        return false;
    return feature->GetValue(outValue) == VmbErrorSuccess;
}

static void printCaptureExposureGain(CameraPtr camera, const char* context)
{
    double exposure = 0.0;
    bool hasExposure = tryGetFeatureDouble(camera, "ExposureTimeAbs", exposure)
                    || tryGetFeatureDouble(camera, "ExposureTime", exposure);

    double gain = 0.0;
    bool hasGain = tryGetFeatureDouble(camera, "Gain", gain)
                || tryGetFeatureDouble(camera, "GainRaw", gain)
                || tryGetFeatureDouble(camera, "GainAbs", gain);

    std::cout << " [" << context << "] capture settings: exposure=";
    if (hasExposure)
        std::cout << exposure << " us";
    else
        std::cout << "<unavailable>";

    std::cout << ", gain=";
    if (hasGain)
        std::cout << gain;
    else
        std::cout << "<unavailable>";
    std::cout << "\n";
}


double autoTuneExposure(CameraPtr camera, FeaturePtr exposureFeature, double startExposure)
{
    double minExposure = 0.0, maxExposure = 0.0;
    exposureFeature->GetRange(minExposure, maxExposure);
 
    double lowBound = minExposure;
    double highBound = (double) 1000.0; // arbitrary high value to start the search
    double exposure = startExposure;
    bool captureFailed = false;
    int iterationsCompleted = 0;
 
    for (int iter = 0; iter < MAX_EXPOSURE_SEARCH_ITERATIONS; iter++)
    {
        iterationsCompleted = iter + 1;

        VmbErrorType setErr = exposureFeature->SetValue(exposure);
        if (setErr != VmbErrorSuccess)
        {   
            std::cout << " Warning: failed to set exposure " << exposure
            << " us during auto-tune, error code: " << setErr << "\n";
            break;
        }
 
        double actual = 0.0;
        exposureFeature->GetValue(actual);
        exposure = actual; // camera may have clamped/quantized it
 
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
 
        std::vector<VmbUchar_t> buffer;
        VmbUchar_t minIntensity, maxIntensity;
        VmbUint32_t width, height;
        std::cout << " [auto-exposure] iteration " << (iter + 1) << "\n";
        printCaptureExposureGain(camera, "auto-exposure");
        if (!captureFrame(camera, width, height, buffer, minIntensity, maxIntensity))
        {
            std::cout << " Warning: capture failed during exposure auto-tune; resetting acquisition state and retrying once\n";
            resetAcquisitionState(camera);
            printCaptureExposureGain(camera, "auto-exposure retry");

            if (!captureFrame(camera, width, height, buffer, minIntensity, maxIntensity))
            {
                captureFailed = true;
                std::cout << " Warning: retry capture also failed during exposure auto-tune, keeping current exposure\n";
                break;
            }
        }
 
        std::cout << " [auto-exposure] exposure=" << exposure << " us -> peak intensity="
        << (int)maxIntensity << "\n";
 
        if ((int)maxIntensity >= SATURATION_TARGET_LOW && (int)maxIntensity <= SATURATION_TARGET_HIGH)
        {
            std::cout << " Peak intensity in target range, stopping search.\n";
            return exposure;
        }
 
        if ((int)maxIntensity >= SATURATION_MAX_VALUE)
        {
            // Fully saturated: cut hard, don't trust this as an upper bound sample.
            highBound = exposure;
            exposure = (lowBound + exposure) / 2.0;
        }
        else if ((int)maxIntensity > SATURATION_TARGET_HIGH)
        {
            // Too bright but not clipped -- treat as a valid upper bound.
            highBound = exposure;
            exposure = (lowBound + exposure) / 2.0;
        }
        else
        {
            // Too dim -- treat as a valid lower bound.
            lowBound = exposure;
            exposure = (exposure + highBound) / 2.0;
        }
    }

    if (captureFailed)
    {
        std::cout << " Auto-exposure search aborted due to frame timeout after "
                  << iterationsCompleted << " iteration(s); using last camera-applied exposure: "
                  << exposure << " us\n";
    }
    else
    {
        std::cout << " Auto-exposure search did not fully converge within "
                  << MAX_EXPOSURE_SEARCH_ITERATIONS << " iterations; using best value found: "
                  << exposure << " us\n";
    }

    return exposure;
}

int calibrate()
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

    // --- Load ROI from compiled runtime config ---
    VmbUint32_t requestedWidth = static_cast<VmbUint32_t>(RunConfig::ROI_WIDTH);
    VmbUint32_t requestedHeight = static_cast<VmbUint32_t>(RunConfig::ROI_HEIGHT);
    std::cout << "Using configured frame dimensions: " << requestedWidth
              << " x " << requestedHeight << "\n";

    // --- Apply the requested ROI ---
    // Reset offsets to 0 first -- otherwise growing Width/Height can fail if
    // the current OffsetX/OffsetY leaves no room on the sensor for the new size.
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

    VmbInt64_t clampedWidth  = clampToFeatureRange(widthFeature, (VmbInt64_t)requestedWidth);
    VmbInt64_t clampedHeight = clampToFeatureRange(heightFeature, (VmbInt64_t)requestedHeight);

    if (clampedWidth != (VmbInt64_t)requestedWidth || clampedHeight != (VmbInt64_t)requestedHeight)
    {
        std::cout << "Requested " << requestedWidth << " x " << requestedHeight
                  << " isn't valid for this sensor (min/max/step constraints) -- "
                  << "using " << clampedWidth << " x " << clampedHeight << " instead\n";
    }

    if (widthFeature->SetValue(clampedWidth) != VmbErrorSuccess)
    {
        std::cout << "Failed to set Width\n";
        camera->Close();
        system.Shutdown();
        return 1;
    }
    if (heightFeature->SetValue(clampedHeight) != VmbErrorSuccess)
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

        VmbInt64_t desiredOffsetX = (widthMax - clampedWidth) / 2;
        VmbInt64_t desiredOffsetY = (heightMax - clampedHeight) / 2;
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

    // --- Make sure exposure is actually under manual control ---
    // Many Allied Vision cameras boot with ExposureAuto = Continuous, which
    // will silently override any ExposureTimeAbs value set below on the
    // next auto-exposure cycle.
    FeaturePtr exposureAutoFeature;
    if (camera->GetFeatureByName("ExposureAuto", exposureAutoFeature) == VmbErrorSuccess)
    {
        if (exposureAutoFeature->SetValue("Off") != VmbErrorSuccess)
        {
            std::cout << "Warning: could not disable ExposureAuto -- exposure may not stick\n";
        }
        else
        {
            std::cout << "ExposureAuto disabled\n";
        }
    }

    // --- Disable other auto features that could affect image consistency ---
    FeaturePtr gainAutoFeature;
    if (camera->GetFeatureByName("GainAuto", gainAutoFeature) == VmbErrorSuccess)
    {
        gainAutoFeature->SetValue("Off");
    }
    
    FeaturePtr whiteBalAutoFeature;
    if (camera->GetFeatureByName("BalanceWhiteAuto", whiteBalAutoFeature) == VmbErrorSuccess)
    {
        whiteBalAutoFeature->SetValue("Off");
    }

    // Force free-running acquisition for auto-tune snapshots.
    // If TriggerMode stays On, AcquireSingleImage can block until an external trigger arrives.
    FeaturePtr triggerModeFeature;
    if (camera->GetFeatureByName("TriggerMode", triggerModeFeature) == VmbErrorSuccess)
    {
        if (triggerModeFeature->SetValue("Off") != VmbErrorSuccess)
        {
            std::cout << "Warning: could not set TriggerMode=Off; frame capture may timeout if external trigger is required\n";
        }
        else
        {
            std::cout << "TriggerMode set to Off for calibration capture\n";
        }
    }

    // --- Set exposure to minimum ---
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

    std::cout << "Auto-tuning exposure to target peak intensity "
              <<SATURATION_TARGET_LOW << "-" << SATURATION_TARGET_HIGH << "...\n";

    resetAcquisitionState(camera);
    
    double actualExposure = autoTuneExposure(camera, exposureFeature, start_exposure);
    std::cout << "Auto-tuned exposure time: " << actualExposure << " us\n";

    // --- Allow camera to stabilize after settings change ---
    std::cout << "Stabilizing camera (waiting 500ms)...\n";
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // --- Capture frame ---
    std::vector<VmbUchar_t> buffer;
    VmbUchar_t minIntensity, maxIntensity;
    VmbUint32_t capturedWidth, capturedHeight;

    resetAcquisitionState(camera);
    printCaptureExposureGain(camera, "calibration final capture");

    if (!captureFrame(camera, capturedWidth, capturedHeight, buffer, minIntensity, maxIntensity))
    {
        std::cout << "Frame capture failed\n";
        camera->Close();
        system.Shutdown();
        return 1;
    }

    std::cout << "Captured frame: " << capturedWidth << " x " << capturedHeight << "\n";
    std::cout << "Min intensity: " << (int)minIntensity << "\n";
    std::cout << "Max intensity: " << (int)maxIntensity << "\n";

    // --- Save PGM file ---
    if (!savePGM("calibrated_frame.pgm", buffer, capturedWidth, capturedHeight))
    {
        std::cout << "Failed to save PGM file\n";
        camera->Close();
        system.Shutdown();
        return 1;
    }
    std::cout << "Saved calibrated_frame.pgm\n";

    // --- Save parameters ---
    std::ofstream paramFile("calibration_params.txt");
    if (paramFile.is_open())
    {
        paramFile << "ExposureTime=" << actualExposure << "\n";
        paramFile << "Width=" << capturedWidth << "\n";
        paramFile << "Height=" << capturedHeight << "\n";
        paramFile << "MinIntensity=" << (int)minIntensity << "\n";
        paramFile << "MaxIntensity=" << (int)maxIntensity << "\n";
        paramFile.close();
        std::cout << "Saved parameters to calibration_params.txt\n";
    }
    else
    {
        std::cout << "Failed to save parameter file\n";
    }

    camera->Close();
    system.Shutdown();

    return 0;
}