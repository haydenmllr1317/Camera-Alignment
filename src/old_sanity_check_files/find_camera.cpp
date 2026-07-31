#include <iostream>
#include <VimbaCPP/Include/VimbaCPP.h>

using namespace AVT::VmbAPI;

int main()
{
    std::cout << "Starting Vimba...\n";

    VimbaSystem& system = VimbaSystem::GetInstance();

    VmbErrorType err = system.Startup();

    if (err != VmbErrorSuccess)
    {
        std::cout << "Could not start Vimba. Error: "
                  << err << "\n";
        return 1;
    }

    CameraPtrVector cameras;

    err = system.GetCameras(cameras);

    if (err != VmbErrorSuccess)
    {
        std::cout << "Could not get cameras. Error: "
                  << err << "\n";
        system.Shutdown();
        return 1;
    }

    std::cout << "Found "
              << cameras.size()
              << " camera(s)\n\n";


    if (cameras.empty())
    {
        std::cout << "No cameras connected.\n";
        system.Shutdown();
        return 0;
    }


    CameraPtr camera = cameras[0];

    err = camera->Open(VmbAccessModeFull);

    if (err != VmbErrorSuccess)
    {
        std::cout << "Could not open camera. Error: "
                  << err << "\n";
        system.Shutdown();
        return 1;
    }


    std::string value;


    if (camera->GetID(value) == VmbErrorSuccess)
        std::cout << "Camera ID: "
                  << value << "\n";


    if (camera->GetName(value) == VmbErrorSuccess)
        std::cout << "Camera Name: "
                  << value << "\n";


    if (camera->GetModel(value) == VmbErrorSuccess)
        std::cout << "Model: "
                  << value << "\n";


    if (camera->GetSerialNumber(value) == VmbErrorSuccess)
        std::cout << "Serial Number: "
                  << value << "\n";


    if (camera->GetInterfaceID(value) == VmbErrorSuccess)
        std::cout << "Interface ID: "
                  << value << "\n";


    camera->Close();

    system.Shutdown();

    std::cout << "\nDone.\n";

    return 0;
}