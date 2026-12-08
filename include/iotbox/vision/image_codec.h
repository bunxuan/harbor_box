// image_codec.h — 帧解码 / JPEG 编码 / base64（OpenCV 侧公共小工具）
//
//   · decodeFrameToBgr: 帧池 FrameHandle -> BGR（JPEG 走 imdecode；BGR/RGB 视图 clone）
//   · jpegBase64:       cv::Mat -> JPEG(quality) -> base64
//   · base64Encode:     通用 base64（报告配图 / 人员告警图共用）
//
// 只做"帧/图 -> 字节串"，不持有帧；核心库不依赖本文件（无 OpenCV 时不编译）。
#ifndef IOTBOX_IMAGE_CODEC_H
#define IOTBOX_IMAGE_CODEC_H

#include <opencv2/core.hpp>

#include <string>
#include <vector>

#include "iotbox/driver/driver.h"

namespace iotbox {

bool decodeFrameToBgr(const FrameHandle& frame, FrameBlockPool& pool, cv::Mat& bgr);

std::string base64Encode(const std::vector<unsigned char>& data);

// 失败返回 false 并清空 outBase64。
bool jpegBase64(const cv::Mat& bgr, int quality, std::string& outBase64);

} // namespace iotbox

#endif // IOTBOX_IMAGE_CODEC_H
