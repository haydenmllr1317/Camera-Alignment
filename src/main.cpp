#include "calibrate.h"
#include "dark_frame.h"
#include "steering.h"
#include "reliability_check.h"

int main() {
    calibrate();
    darkFrame();
    steer();
    return 0;
}