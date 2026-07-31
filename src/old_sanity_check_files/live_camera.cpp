#include <iostream>
#include <opencv2/opencv.hpp>

#include <VimbaCPP/Include/VimbaCPP.h>

using namespace AVT::VmbAPI;

int main()
{
    VimbaSystem& system = VimbaSystem::GetInstance();

    if (system.Startup() != VmbErrorSuccess)
    {
        std::cout << "Could not start Vimba\n";
        return -1;
    }

    CameraPtrVector cameras;

    system.GetCameras(cameras);

    if (cameras.empty())
    {
        std::cout << "No camera found\n";
        system.Shutdown();
        return -1;
    }

    CameraPtr camera = cameras[0];

    if (camera->Open(VmbAccessModeFull) != VmbErrorSuccess)
    {
        std::cout << "Could not open camera\n";
        system.Shutdown();
        return -1;
    }

    std::cout << "Camera opened\n";


    // Allocate frame buffer
    const int width = 1280;
    const int height = 1024;

    const int bufferSize = width * height;

    FramePtr frame(new Frame(bufferSize));

    FramePtrVector frames;
    frames.push_back(frame);


    while (true)
    {
        VmbUint32_t completed = 0;

        VmbErrorType err =
            camera->AcquireMultipleImages(
                frames,
                2000,
                completed
            );


        if (err != VmbErrorSuccess || completed == 0)
        {
            std::cout << "Capture failed\n";
            continue;
        }


        VmbUchar_t* imageBuffer = nullptr;

        frame->GetImage(imageBuffer);


        VmbUint32_t imageWidth;
        VmbUint32_t imageHeight;

        frame->GetWidth(imageWidth);
        frame->GetHeight(imageHeight);


        cv::Mat image(
            imageHeight,
            imageWidth,
            CV_8UC1,
            imageBuffer
        );


        cv::imshow(
            "Mako U-130B Live",
            image
        );


        if (cv::waitKey(1) == 27)
        {
            break;
        }
    }


    camera->Close();

    system.Shutdown();

    return 0;
}