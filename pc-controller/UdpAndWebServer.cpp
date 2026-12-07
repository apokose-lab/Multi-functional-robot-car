#include "UdpAndWebServer.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <sstream>

namespace rc
{

namespace
{
int64_t steadyNowUs()
{
    using namespace std::chrono;
    return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
}

#ifdef _WIN32
struct WinsockInit
{
    WinsockInit()
    {
        WSADATA wsa{};
        WSAStartup(MAKEWORD(2, 2), &wsa);
    }
};
void ensureWinsock()
{
    static WinsockInit s_init;
}
#endif
} // namespace

// =============================================================================
// 1. ESP32 UDP CLIENT IMPLEMENTATION
// =============================================================================
EspUdpClient::EspUdpClient() = default;

EspUdpClient::~EspUdpClient()
{
    stop();
}

bool EspUdpClient::start()
{
#ifdef _WIN32
    ensureWinsock();
    if (running_.load()) return true;

    SOCKET s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s == INVALID_SOCKET) return false;

    BOOL broadcast = TRUE;
    setsockopt(s, SOL_SOCKET, SO_BROADCAST, reinterpret_cast<const char*>(&broadcast), sizeof(broadcast));

    DWORD rcvTimeoutMs = 50;
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&rcvTimeoutMs), sizeof(rcvTimeoutMs));

    int rcvBuf = 262144;
    setsockopt(s, SOL_SOCKET, SO_RCVBUF, reinterpret_cast<const char*>(&rcvBuf), sizeof(rcvBuf));

    sockaddr_in local{};
    local.sin_family      = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    local.sin_port        = htons(0);
    if (bind(s, reinterpret_cast<sockaddr*>(&local), sizeof(local)) == SOCKET_ERROR)
    {
        closesocket(s);
        return false;
    }

    sock_ = static_cast<uintptr_t>(s);
    running_.store(true);
    rxThread_ = std::thread(&EspUdpClient::rxLoop, this);
    return true;
#else
    return false;
#endif
}

void EspUdpClient::stop()
{
    if (!running_.exchange(false)) return;
#ifdef _WIN32
    if (sock_ != static_cast<uintptr_t>(INVALID_SOCKET))
    {
        closesocket(static_cast<SOCKET>(sock_));
        sock_ = static_cast<uintptr_t>(INVALID_SOCKET);
    }
#endif
    if (rxThread_.joinable()) rxThread_.join();
}

void EspUdpClient::setTargetIp(const std::string& ip)
{
    std::lock_guard<std::mutex> lk(mtx_);
    configuredIp_ = ip;
    if (!ip.empty()) discoveredIp_ = ip;
}

bool EspUdpClient::transmitPacket(UdpCmdPacket& pkt)
{
#ifdef _WIN32
    if (!running_.load()) return false;
    std::string targetIp;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        pkt.seq      = nextSeq_++;
        lastSentSeq_ = pkt.seq;
        lastSentUs_  = steadyNowUs();
        targetIp =
            !configuredIp_.empty() ? configuredIp_ : (!discoveredIp_.empty() ? discoveredIp_ : "255.255.255.255");
    }

    pkt.checksum = computeXorBytes(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - 1);

    sockaddr_in dest{};
    dest.sin_family = AF_INET;
    dest.sin_port   = htons(8888);
    if (inet_pton(AF_INET, targetIp.c_str(), &dest.sin_addr) != 1)
    {
        dest.sin_addr.s_addr = INADDR_BROADCAST;
    }

    const int sent = sendto(static_cast<SOCKET>(sock_), reinterpret_cast<const char*>(&pkt), sizeof(pkt), 0,
                            reinterpret_cast<const sockaddr*>(&dest), sizeof(dest));

    // Probe all local subnet broadcasts (including Windows Mobile Hotspot 192.168.137.255!)
    // and 192.168.4.1 (SoftAP default) whenever not yet connected — even if a manual IP had a typo!
    bool     isConn = false;
    uint32_t curSeq = 0;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        isConn = (steadyNowUs() - lastRxUs_ < 1500000);
        curSeq = pkt.seq;
    }
    if (!isConn && (curSeq % 6 == 1))
    {
        SOCKET s           = static_cast<SOCKET>(sock_);
        auto   sendProbeTo = [&](uint32_t addrNetOrder)
        {
            sockaddr_in pDest{};
            pDest.sin_family      = AF_INET;
            pDest.sin_port        = htons(8888);
            pDest.sin_addr.s_addr = addrNetOrder;
            sendto(s, reinterpret_cast<const char*>(&pkt), sizeof(pkt), 0, reinterpret_cast<const sockaddr*>(&pDest),
                   sizeof(pDest));
        };

        // 1. Enumerate every active IPv4 adapter (Wi-Fi, Windows Mobile Hotspot, Ethernet)
        INTERFACE_INFO ifList[32]{};
        DWORD          bytesRet = 0;
        if (WSAIoctl(s, SIO_GET_INTERFACE_LIST, nullptr, 0, ifList, sizeof(ifList), &bytesRet, nullptr, nullptr) == 0)
        {
            const size_t count = bytesRet / sizeof(INTERFACE_INFO);
            for (size_t i = 0; i < count; ++i)
            {
                if ((ifList[i].iiFlags & IFF_UP) && !(ifList[i].iiFlags & IFF_LOOPBACK))
                {
                    const uint32_t ip   = ifList[i].iiAddress.AddressIn.sin_addr.s_addr;
                    const uint32_t mask = ifList[i].iiNetmask.AddressIn.sin_addr.s_addr;
                    if (ip != 0 && mask != 0)
                    {
                        sendProbeTo(ip | (~mask));
                    }
                }
            }
        }

        // 2. Explicit fallbacks for Windows Mobile Hotspot (192.168.137.255) & ESP32 SoftAP (192.168.4.1)
        in_addr hsAddr{}, apAddr{};
        inet_pton(AF_INET, "192.168.137.255", &hsAddr);
        inet_pton(AF_INET, "192.168.4.1", &apAddr);
        sendProbeTo(hsAddr.s_addr);
        sendProbeTo(apAddr.s_addr);
    }
    return sent == sizeof(pkt);
#else
    (void)pkt;
    return false;
#endif
}

void EspUdpClient::sendDrive(DriveCmd cmd, uint8_t pidMode, double lidarOffsetDeg)
{
    UdpCmdPacket pkt{};
    pkt.cmdType          = NET_CMD_DRIVE;
    pkt.vx               = static_cast<int16_t>(std::clamp(cmd.vx, -255, 255));
    pkt.vy               = static_cast<int16_t>(std::clamp(cmd.vy, -255, 255));
    pkt.omega            = static_cast<int16_t>(std::clamp(cmd.omega, -255, 255));
    pkt.pidMode          = pidMode;
    pkt.flags            = cmd.closeApproach ? NET_FLAG_CLOSE_APPROACH : 0;
    pkt.lidarOffsetDeg10 = static_cast<int16_t>(std::lround(lidarOffsetDeg * 10.0));
    transmitPacket(pkt);
}

void EspUdpClient::sendOneShotCommand(uint8_t cmdType, uint8_t flags, uint8_t armAction)
{
    UdpCmdPacket pkt{};
    pkt.cmdType   = cmdType;
    pkt.flags     = flags;
    pkt.armAction = armAction;
    transmitPacket(pkt);
}

void EspUdpClient::sendArmCommand(uint8_t armAction, int16_t distMm, int16_t heightMm)
{
    UdpCmdPacket pkt{};
    pkt.cmdType       = NET_CMD_ARM;
    pkt.armAction     = armAction;
    pkt.armDistanceMm = distMm;
    pkt.armHeightMm   = heightMm;
    transmitPacket(pkt);
}

void EspUdpClient::rxLoop()
{
#ifdef _WIN32
    uint8_t     buf[2048];
    uint32_t    previousUptime      = 0;
    int64_t     previousTelemetryUs = 0;
    std::string telemetryPeer;
    while (running_.load())
    {
        sockaddr_in sender{};
        int         senderLen = sizeof(sender);
        const int   n         = recvfrom(static_cast<SOCKET>(sock_), reinterpret_cast<char*>(buf), sizeof(buf), 0,
                                         reinterpret_cast<sockaddr*>(&sender), &senderLen);
        if (n <= 0)
        {
            std::lock_guard<std::mutex> lk(mtx_);
            if (steadyNowUs() - lastRxUs_ > 1500000)
            {
                status_.connected = false;
            }
            continue;
        }

        char ipStr[INET_ADDRSTRLEN]{};
        inet_ntop(AF_INET, &sender.sin_addr, ipStr, sizeof(ipStr));
        const int64_t nowUs = steadyNowUs();

        // 1. Telemetry packet ('R', 'T')
        if (n == static_cast<int>(sizeof(UdpTelemetryPacket)) && buf[0] == 'R' && buf[1] == 'T')
        {
            const uint8_t      expected = computeXorBytes(buf, sizeof(UdpTelemetryPacket) - 1);
            UdpTelemetryPacket tel{};
            std::memcpy(&tel, buf, sizeof(tel));
            if (tel.checksum == expected && (tel.version == 2 || tel.version == 3))
            {
                std::lock_guard<std::mutex> lk(mtx_);
                const bool                  wasDisconnected = (nowUs - lastRxUs_ > 1500000);
                const bool newSession = nowUs - previousTelemetryUs > 1500000 || telemetryPeer != ipStr;
                if (!newSession && static_cast<int32_t>(tel.uptimeMs - previousUptime) <= 0) continue;
                previousUptime      = tel.uptimeMs;
                previousTelemetryUs = nowUs;
                telemetryPeer       = ipStr;
                lastRxUs_           = nowUs;
                discoveredIp_       = ipStr;
                if (wasDisconnected && !configuredIp_.empty() && configuredIp_ != ipStr)
                {
                    configuredIp_ = ipStr; // Auto-heal manual IP typo when real ESP32 responds!
                }
                status_.connected = true;
                status_.peerIp    = ipStr;
                if (tel.seqAck == lastSentSeq_ && lastSentUs_ > 0)
                {
                    const double sampleRtt = (nowUs - lastSentUs_) * 0.001;
                    status_.rttMs = (status_.rttMs <= 0.1) ? sampleRtt : (0.75 * status_.rttMs + 0.25 * sampleRtt);
                }
                status_.lidarHz     = tel.lidarHz10 * 0.1;
                status_.safetyFlags = tel.safetyFlags;
                status_.armStatus   = tel.armStatus;
                status_.rssi        = tel.wifiRssi;
                for (int i = 0; i < 4; ++i)
                {
                    status_.rpm[i]  = tel.wheelRpm[i];
                    status_.pwm[i]  = tel.wheelPwm[i];
                    status_.sign[i] = tel.encSign[i];
                }
                for (int i = 0; i < 3; ++i)
                {
                    if (tel.usMm[i] == UINT16_MAX) continue;
                    status_.usMm[i]         = tel.usMm[i];
                    status_.usReceivedAt[i] = nowUs;
                }
                for (int i = 0; i < 5; ++i) status_.sectorMm[i] = tel.lidarSectorMm[i];
            }
        }
        // 2. Binary LiDAR Scan Chunk ('R', 'S')
        else if (n >= static_cast<int>(sizeof(UdpScanChunkHeader)) && buf[0] == 'R' && buf[1] == 'S')
        {
            UdpScanChunkHeader hdr{};
            std::memcpy(&hdr, buf, sizeof(hdr));
            const size_t expectedBytes =
                sizeof(UdpScanChunkHeader) + static_cast<size_t>(hdr.pointCount) * sizeof(UdpScanSample);
            if (static_cast<size_t>(n) == expectedBytes && hdr.chunkCount >= 1 && hdr.chunkCount <= 8 &&
                hdr.chunkIndex < hdr.chunkCount)
            {
                uint8_t savedCrc                                     = hdr.checksum;
                reinterpret_cast<UdpScanChunkHeader*>(buf)->checksum = 0;
                const uint8_t computed                               = computeXorBytes(buf, expectedBytes);
                if (savedCrc == computed)
                {
                    const auto* pts = reinterpret_cast<const UdpScanSample*>(buf + sizeof(UdpScanChunkHeader));
                    std::lock_guard<std::mutex> lk(mtx_);
                    const bool                  wasDisconnected = (nowUs - lastRxUs_ > 1500000);
                    lastRxUs_                                   = nowUs;
                    if (wasDisconnected && !configuredIp_.empty() && configuredIp_ != ipStr)
                    {
                        configuredIp_ = ipStr;
                    }
                    status_.connected = true;
                    status_.peerIp    = ipStr;
                    discoveredIp_     = ipStr;

                    if (hdr.scanId != assemblingScanId_)
                    {
                        if (!hasReadyScan_ && assemblingPoints_.size() >= 160)
                        {
                            readyScan_    = std::move(assemblingPoints_);
                            hasReadyScan_ = true;
                        }
                        assemblingScanId_         = hdr.scanId;
                        assemblingExpectedChunks_ = hdr.chunkCount;
                        assemblingReceivedMask_   = 0;
                        assemblingPoints_.clear();
                        assemblingPoints_.reserve(512);
                    }

                    const uint8_t bit = static_cast<uint8_t>(1u << hdr.chunkIndex);
                    if ((assemblingReceivedMask_ & bit) == 0)
                    {
                        assemblingReceivedMask_ |= bit;
                        for (uint16_t i = 0; i < hdr.pointCount; ++i)
                        {
                            assemblingPoints_.push_back({static_cast<double>(pts[i].angleQ6) / 64.0,
                                                         static_cast<double>(pts[i].distanceQ2) / 4.0});
                        }
                        const uint8_t fullMask = static_cast<uint8_t>((1u << assemblingExpectedChunks_) - 1u);
                        if (assemblingReceivedMask_ == fullMask)
                        {
                            readyScan_    = std::move(assemblingPoints_);
                            hasReadyScan_ = true;
                        }
                    }
                }
            }
        }
    }
#endif
}

bool EspUdpClient::popCompletedScan(std::vector<RawLidarSample>& outScan)
{
    std::lock_guard<std::mutex> lk(mtx_);
    if (!hasReadyScan_) return false;
    outScan       = std::move(readyScan_);
    hasReadyScan_ = false;
    return true;
}

EspLiveStatus EspUdpClient::status() const
{
    std::lock_guard<std::mutex> lk(mtx_);
    EspLiveStatus               s   = status_;
    const int64_t               now = steadyNowUs();
    if (now - lastRxUs_ > 1500000) s.connected = false;
    for (int i = 0; i < 3; ++i)
        if (!s.usReceivedAt[i] || now - s.usReceivedAt[i] > 350000) s.usMm[i] = UINT16_MAX;
    return s;
}

// =============================================================================
// 2. EMBEDDED LOCAL HTTP SERVER IMPLEMENTATION
// =============================================================================
LocalHttpServer::~LocalHttpServer()
{
    stop();
}

bool LocalHttpServer::start(uint16_t port, HandlerFn handler, bool lanAccess)
{
#ifdef _WIN32
    ensureWinsock();
    if (running_.load()) return true;
    handler_ = std::move(handler);

    SOCKET ls = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (ls == INVALID_SOCKET) return false;

    BOOL reuse = TRUE;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    // Dashboard, SLAM and the vision client run on the same PC, so loopback is enough.
    // The API has no authentication; --lan exposes it to every host on the network.
    addr.sin_addr.s_addr = htonl(lanAccess ? INADDR_ANY : INADDR_LOOPBACK);
    addr.sin_port        = htons(port);

    if (bind(ls, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == SOCKET_ERROR || listen(ls, 64) == SOCKET_ERROR)
    {
        closesocket(ls);
        return false;
    }

    listenSock_ = static_cast<uintptr_t>(ls);
    running_.store(true);
    acceptThread_ = std::thread(&LocalHttpServer::acceptLoop, this);
    return true;
#else
    (void)port;
    (void)handler;
    (void)lanAccess;
    return false;
#endif
}

void LocalHttpServer::stop()
{
    if (!running_.exchange(false)) return;
#ifdef _WIN32
    if (listenSock_ != static_cast<uintptr_t>(INVALID_SOCKET))
    {
        closesocket(static_cast<SOCKET>(listenSock_));
        listenSock_ = static_cast<uintptr_t>(INVALID_SOCKET);
    }
#endif
    if (acceptThread_.joinable()) acceptThread_.join();
    for (int wait = 0; wait < 40 && activeWorkers_.load() > 0; ++wait)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

void LocalHttpServer::acceptLoop()
{
#ifdef _WIN32
    while (running_.load())
    {
        sockaddr_in clientAddr{};
        int         len = sizeof(clientAddr);
        SOCKET      cs  = accept(static_cast<SOCKET>(listenSock_), reinterpret_cast<sockaddr*>(&clientAddr), &len);
        if (cs == INVALID_SOCKET) continue;

        // Dispatch every HTTP connection concurrently so Chrome's idle speculative pre-connect
        // sockets NEVER block /api/state or WASD /api/control!
        if (activeWorkers_.load() < 32)
        {
            ++activeWorkers_;
            std::thread(
                [this, cs]()
                {
                    handleClient(static_cast<uintptr_t>(cs));
                    --activeWorkers_;
                })
                .detach();
        }
        else
        {
            closesocket(cs);
        }
    }
#endif
}

void LocalHttpServer::handleClient(uintptr_t clientSock)
{
#ifdef _WIN32
    SOCKET cs        = static_cast<SOCKET>(clientSock);
    DWORD  timeoutMs = 600;
    setsockopt(cs, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeoutMs), sizeof(timeoutMs));
    setsockopt(cs, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&timeoutMs), sizeof(timeoutMs));

    std::string req;
    req.reserve(2048);
    char   chunk[1024];
    size_t headerEnd  = std::string::npos;
    size_t contentLen = 0;

    while (req.size() < 65536)
    {
        const int n = recv(cs, chunk, sizeof(chunk), 0);
        if (n <= 0) break;
        req.append(chunk, static_cast<size_t>(n));
        if (headerEnd == std::string::npos)
        {
            headerEnd = req.find("\r\n\r\n");
            if (headerEnd != std::string::npos)
            {
                const std::string headers = req.substr(0, headerEnd);
                auto              pos     = headers.find("Content-Length:");
                if (pos == std::string::npos) pos = headers.find("content-length:");
                if (pos != std::string::npos)
                {
                    contentLen = static_cast<size_t>(std::strtoul(headers.c_str() + pos + 15, nullptr, 10));
                }
                if (headers.find("100-continue") != std::string::npos ||
                    headers.find("100-Continue") != std::string::npos)
                {
                    const char* cont = "HTTP/1.1 100 Continue\r\n\r\n";
                    send(cs, cont, static_cast<int>(std::strlen(cont)), 0);
                }
            }
        }
        if (headerEnd != std::string::npos && req.size() >= headerEnd + 4 + contentLen)
        {
            break;
        }
    }

    if (headerEnd != std::string::npos)
    {
        std::istringstream lineStream(req.substr(0, req.find("\r\n")));
        std::string        method, path;
        lineStream >> method >> path;
        const std::string body = req.substr(headerEnd + 4, contentLen);

        std::string contentType = "application/json; charset=utf-8";
        int         status      = 200;
        std::string respBody;

        if (method == "OPTIONS")
        {
            status = 204;
        }
        else if (handler_)
        {
            respBody = handler_(method, path, body, contentType, status);
        }

        const char* statusText = (status == 200)   ? "OK"
                                 : (status == 204) ? "No Content"
                                 : (status == 400) ? "Bad Request"
                                 : (status == 404) ? "Not Found"
                                                   : "Error";

        std::ostringstream hdr;
        hdr << "HTTP/1.1 " << status << ' ' << statusText << "\r\n"
            << "Content-Type: " << contentType << "\r\n"
            << "Cache-Control: no-store\r\n"
            << "Connection: close\r\n"
            << "Content-Length: " << respBody.size() << "\r\n\r\n";

        const std::string hdrStr = hdr.str();
        send(cs, hdrStr.data(), static_cast<int>(hdrStr.size()), 0);
        if (!respBody.empty())
        {
            size_t totalSent = 0;
            while (totalSent < respBody.size())
            {
                const int s = send(cs, respBody.data() + totalSent, static_cast<int>(respBody.size() - totalSent), 0);
                if (s <= 0) break;
                totalSent += static_cast<size_t>(s);
            }
        }
    }

    closesocket(cs);
#endif
}

// =============================================================================
// 3. MINIMAL JSON PARSING HELPERS
// =============================================================================
namespace
{
size_t findJsonValueStart(const std::string& json, const char* key)
{
    const std::string pattern = std::string("\"") + key + "\"";
    size_t            pos     = json.find(pattern);
    if (pos == std::string::npos) return std::string::npos;
    pos = json.find(':', pos + pattern.size());
    if (pos == std::string::npos) return std::string::npos;
    ++pos;
    while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\r' || json[pos] == '\n'))
    {
        ++pos;
    }
    return pos < json.size() ? pos : std::string::npos;
}
} // namespace

std::optional<double> jsonNumber(const std::string& json, const char* key)
{
    const size_t pos = findJsonValueStart(json, key);
    if (pos == std::string::npos) return std::nullopt;
    char*        end = nullptr;
    const double val = std::strtod(json.c_str() + pos, &end);
    if (end == json.c_str() + pos || !std::isfinite(val)) return std::nullopt;
    return val;
}

std::optional<std::string> jsonString(const std::string& json, const char* key)
{
    const size_t pos = findJsonValueStart(json, key);
    if (pos == std::string::npos || json[pos] != '"') return std::nullopt;
    std::string out;
    for (size_t i = pos + 1; i < json.size(); ++i)
    {
        if (json[i] == '\\' && i + 1 < json.size())
        {
            out.push_back(json[++i]);
        }
        else if (json[i] == '"')
        {
            return out;
        }
        else
        {
            out.push_back(json[i]);
        }
    }
    return std::nullopt;
}

std::optional<bool> jsonBool(const std::string& json, const char* key)
{
    const size_t pos = findJsonValueStart(json, key);
    if (pos == std::string::npos) return std::nullopt;
    if (json.compare(pos, 4, "true") == 0) return true;
    if (json.compare(pos, 5, "false") == 0) return false;
    return std::nullopt;
}

} // namespace rc
