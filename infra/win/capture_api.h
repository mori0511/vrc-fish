#pragma once

#include <string>

#include <opencv2/core/mat.hpp>
#include <windows.h>

namespace infra {
namespace win {
namespace capture {

// printHwnd != nullptr: ask that window to draw itself, so it may be covered (not minimized).
bool captureDesktopRectBgr(const RECT& screenRect, cv::Mat* outBgr, std::string* error = nullptr, HWND printHwnd = nullptr);

}  // namespace capture
}  // namespace win
}  // namespace infra
