#pragma once

#include <string>
namespace Northstar {
static std::string BTagMap = ("");


struct NorthstarCamera {
    std::string_view name;
    int Vres;
    int Hres;
    bool ApriltagEnable;
    bool ObjectDetectEnable;
    

}


} //namespace Northstar