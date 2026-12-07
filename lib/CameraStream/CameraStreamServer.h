
#pragma once

#include <esp_http_server.h>
#include "CameraManager.h"

class CameraStreamServer
{
public:
    bool begin(CameraManager& camera);

private:
    static esp_err_t indexHandler(httpd_req_t* request);
    static esp_err_t streamHandler(httpd_req_t* request);
    static esp_err_t statusHandler(httpd_req_t* request);

    static CameraManager* camera;
    httpd_handle_t        server = nullptr;
};
