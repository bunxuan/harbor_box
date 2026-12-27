// egress.h — 业务层需要的"对外投递"契约：图片上传能力（不含任何 HTTP/curl 细节）
//
// 与 messaging.h 并列：业务要的是"把这一帧图传到某个 URL"，而不是"presentation 层"。
//   实现方（CurlCliImageUploader 等）放在 presentation，业务头文件只认这个接口。
//
// 两条上传线共用一个接口，用 kind 区分：
//    INSPECTION  /api/detection/inspection/upload —— 只要图 + 通道 + 预置位（图片归档）
//    SILENT      /api/detection/silent/upload     —— 还要 result_text(服务端校验非空)
//  与报告不同路：报告是"判定结论"走 alarm_upload，这里是"图 + 点位"入库。
//  失败只记日志，不影响本次巡检的判定与报告。
#ifndef IOTBOX_CORE_EGRESS_H
#define IOTBOX_CORE_EGRESS_H

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "iotbox/core/common.h"   // Message（IReportEgress 参数）

namespace iotbox {

enum class ImageUploadKind { INSPECTION, SILENT };

struct ImageUploadRequest {
    // 异步上传必须拥有自己的字节：帧句柄会被尽快归还帧池，不能留下悬空裸指针。
    //   ownedJpeg 持有拷贝；jpeg/len 是给同步实现(curl curl -F)的只读视图。
    std::shared_ptr<const std::vector<std::uint8_t>> ownedJpeg;
    const std::uint8_t* jpeg = nullptr;     // 整帧 JPEG 原始字节
    std::size_t         len  = 0;
    std::string         channel;            // 通道号
    int                 presetSn = 0;       // 设备预置位号(>0)
    std::string         captureTime;        // "YYYY-MM-DD HH:MM:SS"，空则由服务端取
    std::string         url;                // 完整地址；空 = 没有出口，直接返回 0
    ImageUploadKind     kind = ImageUploadKind::INSPECTION;
    std::string         resultText;         // SILENT 必填：服务端不接受空串
    double              confidence = 0.0;   // SILENT 可选

    // 拷贝一段 JPEG 到请求自有内存，并把 jpeg/len 指向该副本。
    void setJpegCopy(const std::uint8_t* data, std::size_t n) {
        auto copy = std::make_shared<std::vector<std::uint8_t>>();
        if (data && n > 0) copy->assign(data, data + n);
        jpeg      = copy->empty() ? nullptr : copy->data();
        len       = copy->size();
        ownedJpeg = std::move(copy);
    }
    // 调用方保证生命周期时直接引用（同步旧路径/测试用）。
    void setJpegRef(const std::uint8_t* data, std::size_t n) {
        ownedJpeg.reset();
        jpeg = data;
        len  = n;
    }
};

class IImageUploader {
public:
    virtual ~IImageUploader() = default;
    // 返回 HTTP 状态码，0 = 未发出/失败。
    virtual int upload(const ImageUploadRequest& req) = 0;
};

// 报告出口：业务侧只"入队"，真正发 HTTP 的线程在实现方（presentation 的 egress 线程）。
//   person 链用它替代直接持有 PresentationLayer*，L2 头文件不再认识 L1 门面。
class IReportEgress {
public:
    virtual ~IReportEgress() = default;
    virtual void enqueueEgress(const Message& m) = 0;
};

// 出站 HTTP：永耀报告是 POST 到任务里的 alarm_upload，不是 MQTT publish。
//   生产实现（CurlCliHttpClient）留在 presentation；业务只认这个接口，便于单测替换。
class IHttpClient {
public:
    virtual ~IHttpClient() = default;
    // 返回 HTTP 状态码；0 表示未发出/失败。body 为已编码好的 JSON 文本。
    virtual int post(const std::string& url, const std::string& token, const std::string& body) = 0;
};

}  // namespace iotbox

#endif  // IOTBOX_CORE_EGRESS_H