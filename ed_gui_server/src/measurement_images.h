#ifndef ED_GUI_SERVER_MEASUREMENT_IMAGES_H_
#define ED_GUI_SERVER_MEASUREMENT_IMAGES_H_

#include <ed/mask.h>
#include <opencv2/core.hpp>

namespace ed_gui_server
{

//! Where an entity is in its measurement's image
struct MeasurementRegions
{
    cv::Rect mask;    //!< the box of the entity's mask; empty for an empty mask
    cv::Rect around;  //!< the mask's box with a border on every side, inside the image; empty for an empty mask
};

/**
 * @brief The images get_entity_info gives of an entity's last measurement: the camera image with everything outside
 * the entity's mask black, and where the mask and the part around it (with a border) are.
 *
 * Example: a mask over x 10..19, y 20..29 of a 640 x 480 image, border 5 -> masked: the whole image, black outside the
 * mask; mask cv::Rect(10, 20, 10, 10), around cv::Rect(5, 15, 20, 20)
 *
 * @param rgb the measurement's colour image (CV_8UC3)
 * @param mask the entity's mask in that image
 * @param border pixels added around the mask's box on every side; negative for the whole image
 * @param masked (output) the colour image, black outside the mask
 * @return the regions of the mask and of the part around it
 */
MeasurementRegions measurementImages(const cv::Mat& rgb, const ed::ImageMask& mask, int border, cv::Mat& masked);

}  // namespace ed_gui_server

#endif  // ED_GUI_SERVER_MEASUREMENT_IMAGES_H_
