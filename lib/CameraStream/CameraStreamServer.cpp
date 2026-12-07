
#include "CameraStreamServer.h"
#include <Arduino.h>
#include <cstdio>
#include <cstring>
#include <vector>
#include <lwip/sockets.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_timer.h>
#include <inttypes.h>

CameraManager* CameraStreamServer::camera = nullptr;

esp_err_t CameraStreamServer::indexHandler(httpd_req_t* request)
{
    const char* page = "<html><body style='text-align:center;font-family:Arial'>"
                       "<h2>Robot Live Camera</h2>"
                       "<img src='/stream' style='width:100%;max-width:640px'>"
                       "</body></html>";

    httpd_resp_set_type(request, "text/html");
    return httpd_resp_sendstr(request, page);
}

// Camera clock for the vision client: milliseconds since boot, the same clock as the
// frame timestamps in the stream's X-Timestamp header. The HTTP server handles one
// request at a time and the stream never returns, so clients read this before opening
// the stream.
esp_err_t CameraStreamServer::statusHandler(httpd_req_t* request)
{
    char body[64];
    snprintf(body, sizeof(body), "{\"uptime_ms\":%" PRIu64 "}",
             static_cast<uint64_t>(esp_timer_get_time() / 1000));
    httpd_resp_set_type(request, "application/json");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    return httpd_resp_sendstr(request, body);
}

esp_err_t CameraStreamServer::streamHandler(httpd_req_t* request)
{
    // Disable Nagle coalescing so partial frames never stall waiting on Windows Delayed-ACK (200 ms+)
    const int sockfd = httpd_req_to_sockfd(request);
    if (sockfd >= 0)
    {
        int one = 1;
        setsockopt(sockfd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    }

    httpd_resp_set_type(request, "multipart/x-mixed-replace; boundary=frame");

    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    httpd_resp_set_hdr(request, "Access-Control-Allow-Origin", "*");

    std::vector<char> txBuf;
    txBuf.reserve(49152);

    while (true)
    {
        camera_fb_t* frame = camera->captureImage();

        if (!frame)
        {
            Serial.println("[ERROR] Frame capture failed!");
            return ESP_FAIL;
        }

        // Capture time of the frame's first DMA buffer, ms since boot (see statusHandler).
        const uint64_t captureMs = static_cast<uint64_t>(frame->timestamp.tv_sec) * 1000u +
                                   static_cast<uint64_t>(frame->timestamp.tv_usec) / 1000u;
        char           header[160];
        const int      headerLength = snprintf(header, sizeof(header),
                                               "--frame\r\n"
                                               "Content-Type: image/jpeg\r\n"
                                               "Content-Length: %u\r\n"
                                               "X-Timestamp: %" PRIu64 "\r\n\r\n",
                                               static_cast<unsigned int>(frame->len), captureMs);

        const size_t totalLen = static_cast<size_t>(headerLength) + frame->len + 2;
        txBuf.resize(totalLen);
        std::memcpy(txBuf.data(), header, static_cast<size_t>(headerLength));
        std::memcpy(txBuf.data() + headerLength, frame->buf, frame->len);
        txBuf[totalLen - 2] = '\r';
        txBuf[totalLen - 1] = '\n';

        // Return DMA frame buffer immediately before network TX so OV3660 DMA never overflows
        camera->releaseImage(frame);

        const esp_err_t result = httpd_resp_send_chunk(request, txBuf.data(), totalLen);
        if (result != ESP_OK)
        {
            Serial.println("[STREAM] Client disconnected");
            break;
        }

        // Yield 1 RTOS tick so the Wi-Fi / LwIP background tasks process ACKs smoothly
        vTaskDelay(1);
    }

    return ESP_OK;
}

bool CameraStreamServer::begin(CameraManager& cameraManager)
{
    camera = &cameraManager;

    httpd_config_t config    = HTTPD_DEFAULT_CONFIG();
    config.server_port       = 80;
    config.ctrl_port         = 32768;
    config.max_open_sockets  = 4;
    config.lru_purge_enable  = true;
    config.stack_size        = 8192;
    config.send_wait_timeout = 2;
    config.recv_wait_timeout = 2;

    if (httpd_start(&server, &config) != ESP_OK)
    {
        Serial.println("[ERROR] HTTP server start failed!");
        return false;
    }

    Serial.println("[OK] HTTP server started");

    httpd_uri_t indexUri = {};
    indexUri.uri         = "/";
    indexUri.method      = HTTP_GET;
    indexUri.handler     = indexHandler;

    httpd_uri_t streamUri = {};
    streamUri.uri         = "/stream";
    streamUri.method      = HTTP_GET;
    streamUri.handler     = streamHandler;

    httpd_uri_t statusUri = {};
    statusUri.uri         = "/status";
    statusUri.method      = HTTP_GET;
    statusUri.handler     = statusHandler;

    esp_err_t indexResult  = httpd_register_uri_handler(server, &indexUri);
    esp_err_t streamResult = httpd_register_uri_handler(server, &streamUri);
    esp_err_t statusResult = httpd_register_uri_handler(server, &statusUri);

    if (indexResult != ESP_OK || streamResult != ESP_OK || statusResult != ESP_OK)
    {
        Serial.println("[ERROR] URI registration failed!");
        return false;
    }

    Serial.println("[OK] URI handlers registered");
    Serial.println("[OK] Camera streaming server ready!");

    return true;
}
