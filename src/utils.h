#pragma once

#include <string>
#include <vector>
#include <VimbaCPP/Include/VimbaCPP.h>

using namespace AVT::VmbAPI;

bool savePGM(const std::string& filename, const std::vector<VmbUchar_t>& buffer,
             VmbUint32_t width, VmbUint32_t height);

bool loadParams(const std::string& filename, double& exposureTime, int& outWidth, int& outHeight);

// 6-param version with intensity tracking
bool captureFrame(CameraPtr camera, VmbUint32_t& outWidth, VmbUint32_t& outHeight,
                   std::vector<VmbUchar_t>& outBuffer, VmbUchar_t& outMin, VmbUchar_t& outMax); 