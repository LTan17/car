#pragma once
#include <NvInfer.h>
#include <iostream>
#include <memory>
#include <mutex>

class MyLogger : public nvinfer1::ILogger
{
public:
  void log(Severity severity, const char *msg) noexcept override
  {
    if (severity <= Severity::kWARNING)
    {
      std::string prefix;
      switch (severity)
      {
      case Severity::kINTERNAL_ERROR:
        prefix = "\033[1;31m[FATAL]\033[0m ";
        break;
      case Severity::kERROR:
        prefix = "\033[1;31m[ERROR]\033[0m ";
        break;
      case Severity::kWARNING:
        prefix = "\033[1;33m[WARN]\033[0m  ";
        break;
      default:
        prefix = "[INFO]  ";
        break;
      }
      std::cout << prefix << msg << std::endl;
    }
  }
};

class TRTShared
{
public:
  static nvinfer1::ILogger &getLogger()
  {
    static MyLogger logger;
    return logger;
  }

  static nvinfer1::IRuntime *getRuntime()
  {
    static std::unique_ptr<nvinfer1::IRuntime> runtime{
        nvinfer1::createInferRuntime(getLogger())};
    return runtime.get();
  }
};