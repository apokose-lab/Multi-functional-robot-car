#ifndef CAMERA_MANAGER_H
#define CAMERA_MANAGER_H

#include "esp_camera.h"

class CameraManager
{
public:
    bool         begin();
    camera_fb_t* captureImage();
    void         releaseImage(camera_fb_t* image);
};

#endif