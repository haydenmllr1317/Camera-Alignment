#include <iostream>
#include "utils.h"
#include <VimbaCPP/Include/VimbaCPP.h>
#include <fstream>
#include <sstream>
#include <chrono>


using namespace AVT::VmbAPI;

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
                   std::vector<VmbUchar_t>& outBuffer, VmbUchar_t& outMin, VmbUchar_t& outMax)
{
    FramePtr frame; // Create a frame object
    std::chrono::steady_clock::time_point before_capture = std::chrono::steady_clock::now();
    VmbErrorType err = camera->AcquireSingleImage(frame, 5000); // Acquire a single image with a timeout of 5000 ms
    if (err != VmbErrorSuccess)
    {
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
        std::cout << "Incomplete frame received\n";
        return false;
    }

    VmbPixelFormatType pixelFormat; // Get the pixel format of the frame
    frame->GetPixelFormat(pixelFormat);
    if (pixelFormat != VmbPixelFormatMono8)
    {
        std::cout << "Non-Mono8 format detected — this script currently only handles Mono8\n";
        return false;
    }

    VmbUchar_t* pBuffer = nullptr; // Pointer to the image buffer
    VmbErrorType imgErr = frame->GetImage(pBuffer); // Get the image buffer from the frame
    if (imgErr != VmbErrorSuccess || pBuffer == nullptr)
    {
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