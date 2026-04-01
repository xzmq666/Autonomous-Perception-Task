#ifndef YOLO_DETECTOR_HPP
#define YOLO_DETECTOR_HPP

#include <onnxruntime_cxx_api.h>
#include <opencv2/opencv.hpp>
#include <vector>
#include <string>
#include <algorithm>

struct Detection {
    cv::Rect box;
    float confidence;
    int classId;
};

class YOLO11Detector {
public:
    YOLO11Detector(const std::string &modelPath, float confThreshold = 0.35f, float iouThreshold = 0.45f)
        : confThreshold_(confThreshold), iouThreshold_(iouThreshold) {
        env_ = Ort::Env(ORT_LOGGING_LEVEL_WARNING, "YOLO11");
        Ort::SessionOptions sessionOptions;
        sessionOptions.SetIntraOpNumThreads(4);
        session_ = Ort::Session(env_, modelPath.c_str(), sessionOptions);

        Ort::AllocatorWithDefaultOptions allocator;
        auto inputName = session_.GetInputNameAllocated(0, allocator);
        inputName_ = inputName.get();
        auto inputShape = session_.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
        inputHeight_ = inputShape[2];
        inputWidth_ = inputShape[3];
        auto outputName = session_.GetOutputNameAllocated(0, allocator);
        outputName_ = outputName.get();
    }

    std::vector<Detection> detect(const cv::Mat &image) {
        cv::Mat blob;
        preprocess(image, blob);
        std::vector<int64_t> inputShape = {1, 3, inputHeight_, inputWidth_};
        size_t inputTensorSize = 1 * 3 * inputHeight_ * inputWidth_;
        std::vector<float> inputTensorValues(inputTensorSize);
        std::memcpy(inputTensorValues.data(), blob.data, inputTensorSize * sizeof(float));

        auto memoryInfo = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
        Ort::Value inputTensor = Ort::Value::CreateTensor<float>(memoryInfo, inputTensorValues.data(), inputTensorSize, inputShape.data(), inputShape.size());

        const char *inputNames[] = {inputName_.c_str()};
        const char *outputNames[] = {outputName_.c_str()};
        auto outputTensors = session_.Run(Ort::RunOptions{nullptr}, inputNames, &inputTensor, 1, outputNames, 1);

        float *outputData = outputTensors[0].GetTensorMutableData<float>();
        auto outputShape = outputTensors[0].GetTensorTypeAndShapeInfo().GetShape();
        return postprocess(outputData, outputShape, image.cols, image.rows);
    }

private:
    Ort::Env env_{nullptr};
    Ort::Session session_{nullptr};
    std::string inputName_;
    std::string outputName_;
    int64_t inputWidth_ = 960;
    int64_t inputHeight_ = 960;
    float confThreshold_;
    float iouThreshold_;

    void preprocess(const cv::Mat &image, cv::Mat &blob) {
        cv::Mat resized;
        cv::resize(image, resized, cv::Size(inputWidth_, inputHeight_));
        cv::Mat rgb;
        cv::cvtColor(resized, rgb, cv::COLOR_BGR2RGB);
        rgb.convertTo(rgb, CV_32F, 1.0 / 255.0);
        std::vector<cv::Mat> channels(3);
        cv::split(rgb, channels);
        blob = cv::Mat(3, std::vector<int>{3, (int)inputHeight_, (int)inputWidth_}.data(), CV_32F);
        for (int c = 0; c < 3; c++) {
            std::memcpy(blob.data + c * inputHeight_ * inputWidth_ * sizeof(float), channels[c].data, inputHeight_ * inputWidth_ * sizeof(float));
        }
    }

    std::vector<Detection> postprocess(float *output, const std::vector<int64_t> &shape, int origWidth, int origHeight) {
        std::vector<Detection> detections;
        std::vector<cv::Rect> boxes;
        std::vector<float> confidences;
        std::vector<int> classIds;
        int numClasses = shape[1] - 4;
        int numPredictions = shape[2];
        float xFactor = (float)origWidth / inputWidth_;
        float yFactor = (float)origHeight / inputHeight_;

        for (int i = 0; i < numPredictions; i++) {
            float maxClassConf = 0;
            int maxClassId = 0;
            for (int c = 0; c < numClasses; c++) {
                float classConf = output[(4 + c) * numPredictions + i];
                if (classConf > maxClassConf) {
                    maxClassConf = classConf;
                    maxClassId = c;
                }
            }
            if (maxClassConf >= confThreshold_) {
                float cx = output[0 * numPredictions + i];
                float cy = output[1 * numPredictions + i];
                float w = output[2 * numPredictions + i];
                float h = output[3 * numPredictions + i];
                int x1 = static_cast<int>((cx - w / 2) * xFactor);
                int y1 = static_cast<int>((cy - h / 2) * yFactor);
                boxes.push_back(cv::Rect(x1, y1, static_cast<int>(w * xFactor), static_cast<int>(h * yFactor)));
                confidences.push_back(maxClassConf);
                classIds.push_back(maxClassId);
            }
        }
        std::vector<int> indices;
        cv::dnn::NMSBoxes(boxes, confidences, confThreshold_, iouThreshold_, indices);
        for (int idx : indices) {
            detections.push_back({boxes[idx], confidences[idx], classIds[idx]});
        }
        return detections;
    }
};

// 画图函数也放这里
inline void drawDetections(cv::Mat &image, const std::vector<Detection> &detections) {
    static const std::vector<std::string> classNames = {"red_cone", "blue_cone", "yellow_cone"};
    static const std::vector<cv::Scalar> classColors = {cv::Scalar(0, 0, 255), cv::Scalar(255, 0, 0), cv::Scalar(0, 255, 255)};
    for (const auto &det : detections) {
        cv::Scalar color = (det.classId < (int)classColors.size()) ? classColors[det.classId] : cv::Scalar(0, 255, 0);
        cv::rectangle(image, det.box, color, 2);
        std::string label = (det.classId < (int)classNames.size() ? classNames[det.classId] : "unknown") + ": " + std::to_string(static_cast<int>(det.confidence * 100)) + "%";
        cv::putText(image, label, cv::Point(det.box.x, det.box.y - 5), cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1);
    }
}

#endif