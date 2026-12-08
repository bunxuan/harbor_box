#include "iotbox/vision/rknn_model.h"

#include <opencv2/imgproc.hpp>

#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>

namespace iotbox {
namespace vision {

RknnModel::~RknnModel() { reset(); }

void RknnModel::reset() {
    if (loaded_ && ctx_) rknn_destroy(ctx_);
    ctx_ = 0;
    loaded_ = false;
    outputAttrs_.clear();
}

bool RknnModel::load(const std::string& p, std::string& err) {
    reset();
    std::ifstream f(p, std::ios::binary);
    if (!f) { err = "open model failed: " + p; return false; }
    std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(f)),
                                      std::istreambuf_iterator<char>());
    if (bytes.empty()) { err = "empty model: " + p; return false; }
    if (rknn_init(&ctx_, bytes.data(), bytes.size(), 0, nullptr) != RKNN_SUCC) {
        err = "rknn_init failed: " + p;
        return false;
    }
    rknn_input_output_num io{};
    if (rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io)) != RKNN_SUCC) {
        err = "rknn_query in_out failed: " + p;
        reset();
        return false;
    }
    nInput_ = static_cast<int>(io.n_input);
    nOutput_ = static_cast<int>(io.n_output);
    if (nInput_ != 1 || nOutput_ <= 0 || nOutput_ > 16) {
        err = "unsupported IO count: " + p;
        reset();
        return false;
    }
    std::memset(&inputAttr_, 0, sizeof(inputAttr_));
    inputAttr_.index = 0;
    if (rknn_query(ctx_, RKNN_QUERY_INPUT_ATTR, &inputAttr_, sizeof(inputAttr_)) != RKNN_SUCC) {
        err = "query input attr failed: " + p;
        reset();
        return false;
    }
    // NHWC: [1,H,W,3]；NCHW: [1,3,H,W]。
    if (inputAttr_.fmt == RKNN_TENSOR_NHWC) {
        inputH_ = static_cast<int>(inputAttr_.dims[1]);
        inputW_ = static_cast<int>(inputAttr_.dims[2]);
    } else {
        inputH_ = static_cast<int>(inputAttr_.dims[2]);
        inputW_ = static_cast<int>(inputAttr_.dims[3]);
    }
    outputAttrs_.resize(static_cast<std::size_t>(nOutput_));
    for (int i = 0; i < nOutput_; ++i) {
        std::memset(&outputAttrs_[static_cast<std::size_t>(i)], 0, sizeof(rknn_tensor_attr));
        outputAttrs_[static_cast<std::size_t>(i)].index = static_cast<std::uint32_t>(i);
        if (rknn_query(ctx_, RKNN_QUERY_OUTPUT_ATTR, &outputAttrs_[static_cast<std::size_t>(i)],
                       sizeof(rknn_tensor_attr)) != RKNN_SUCC) {
            err = "query output attr failed: " + p;
            reset();
            return false;
        }
    }
    path_ = p;
    loaded_ = true;
    return true;
}

bool RknnModel::run(const cv::Mat& bgr, std::vector<RawOutput>& outs) {
    if (!loaded_ || bgr.empty()) return false;
    cv::Mat input;
    if (bgr.size() != cv::Size(inputW_, inputH_)) {
        cv::resize(bgr, input, cv::Size(inputW_, inputH_));
    } else {
        input = bgr;
    }
    if (input.type() != CV_8UC3) {
        cv::cvtColor(input, input, cv::COLOR_GRAY2BGR);
    }

    rknn_input in{};
    in.index = 0;
    in.buf = input.data;
    in.size = static_cast<uint32_t>(input.total() * input.elemSize());
    in.type = RKNN_TENSOR_UINT8;
    in.fmt = RKNN_TENSOR_NHWC;
    in.pass_through = 0;
    if (rknn_inputs_set(ctx_, 1, &in) != RKNN_SUCC) return false;
    if (rknn_run(ctx_, nullptr) != RKNN_SUCC) return false;

    std::vector<rknn_output> raw(static_cast<std::size_t>(nOutput_));
    for (int i = 0; i < nOutput_; ++i) {
        std::memset(&raw[static_cast<std::size_t>(i)], 0, sizeof(rknn_output));
        raw[static_cast<std::size_t>(i)].index = static_cast<std::uint32_t>(i);
        raw[static_cast<std::size_t>(i)].want_float = 1;
    }
    if (rknn_outputs_get(ctx_, static_cast<std::uint32_t>(nOutput_), raw.data(), nullptr) != RKNN_SUCC) {
        return false;
    }
    outs.resize(static_cast<std::size_t>(nOutput_));
    for (int i = 0; i < nOutput_; ++i) {
        const rknn_tensor_attr& a = outputAttrs_[static_cast<std::size_t>(i)];
        RawOutput& o = outs[static_cast<std::size_t>(i)];
        o.dims.clear();
        for (int d = 0; d < static_cast<int>(a.n_dims); ++d)
            o.dims.push_back(static_cast<int>(a.dims[d]));
        int count = 1;
        for (int d : o.dims) count *= d;
        o.data.assign(static_cast<float*>(raw[static_cast<std::size_t>(i)].buf),
                      static_cast<float*>(raw[static_cast<std::size_t>(i)].buf) + count);
    }
    rknn_outputs_release(ctx_, static_cast<std::uint32_t>(nOutput_), raw.data());
    return true;
}

} // namespace vision
} // namespace iotbox
