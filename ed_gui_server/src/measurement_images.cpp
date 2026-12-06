#include "measurement_images.h"

#include <algorithm>

namespace ed_gui_server
{

MeasurementRegions measurementImages(const cv::Mat& rgb, const ed::ImageMask& mask, int border, cv::Mat& masked)
{
    masked = cv::Mat(rgb.rows, rgb.cols, CV_8UC3, cv::Scalar(0, 0, 0));

    cv::Point min(rgb.cols, rgb.rows);
    cv::Point max(-1, -1);
    for (ed::ImageMask::const_iterator it = mask.begin(rgb.cols); it != mask.end(); ++it)
    {
        const cv::Point2i p(it());
        masked.at<cv::Vec3b>(p) = rgb.at<cv::Vec3b>(p);

        min.x = std::min(min.x, p.x);
        min.y = std::min(min.y, p.y);
        max.x = std::max(max.x, p.x);
        max.y = std::max(max.y, p.y);
    }

    MeasurementRegions regions;
    if (max.x < min.x)
        return regions;  // an empty mask
    regions.mask = cv::Rect(min, max + cv::Point(1, 1));  // max is the last pixel of the mask, so it is included
    cv::Rect image(0, 0, rgb.cols, rgb.rows);
    regions.around = border < 0 ? image
                                : cv::Rect(min - cv::Point(border, border), max + cv::Point(border + 1, border + 1)) & image;
    return regions;
}

}  // namespace ed_gui_server
