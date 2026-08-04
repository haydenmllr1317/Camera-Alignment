#include "calibrate.h"
#include "dark_frame.h"
#include "steering.h"
#include "reliability_check.h"
#include <iostream>
#include <limits>

int main() {
    calibrate();
    darkFrame();

    int mode = 0;
    while (mode != 1 && mode != 2)
    {
        std::cout << "Select mode:\n";
        std::cout << "  1) Steering\n";
        std::cout << "  2) Reliability check\n";
        std::cout << "Enter 1 or 2: ";

        if (!(std::cin >> mode))
        {
            std::cin.clear();
            std::cin.ignore(10000, '\n');
            mode = 0;
        }

        if (mode != 1 && mode != 2)
        {
            std::cout << "Invalid selection. Please enter 1 or 2.\n\n";
        }
    }

    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

    if (mode == 1)
    {
        steer();
        return 0;
    }
    else if (mode == 2)
    {
        reliability_check();
        return 0;
    }
}