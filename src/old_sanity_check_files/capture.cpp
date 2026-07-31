#include <iostream>
#include <VimbaCPP/Include/VimbaCPP.h>

using namespace AVT::VmbAPI;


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


    // Get image dimensions

    FeaturePtr widthFeature;
    FeaturePtr heightFeature;

    camera->GetFeatureByName("Width", widthFeature);
    camera->GetFeatureByName("Height", heightFeature);

    VmbInt64_t width;
    VmbInt64_t height;

    widthFeature->GetValue(width);
    heightFeature->GetValue(height);


    std::cout << "Resolution: "
              << width
              << " x "
              << height
              << "\n";


    camera->Close();

    system.Shutdown();

    return 0;
}