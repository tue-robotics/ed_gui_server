#include "../src/measurement_images.h"

#include <gtest/gtest.h>

using ed_gui_server::measurementImages;

/** A 640 x 480 grey image with a mask over x 10..19, y 20..29 */
class MeasurementImages : public ::testing::Test
{
protected:
    void SetUp() override
    {
        rgb = cv::Mat(480, 640, CV_8UC3, cv::Scalar(100, 100, 100));
        mask = ed::ImageMask(640, 480);
        for (int y = 20; y < 30; ++y)
            for (int x = 10; x < 20; ++x)
                mask.addPoint(cv::Point2i(x, y));
    }

    cv::Mat rgb;
    ed::ImageMask mask;
};

TEST_F(MeasurementImages, TheMaskedImageIsBlackOutsideTheMask)
{
    cv::Mat masked;
    measurementImages(rgb, mask, 5, masked);
    EXPECT_EQ(rgb.size(), masked.size());
    EXPECT_EQ(cv::Vec3b(100, 100, 100), masked.at<cv::Vec3b>(25, 15));
    EXPECT_EQ(cv::Vec3b(0, 0, 0), masked.at<cv::Vec3b>(25, 25));
}

TEST_F(MeasurementImages, TheMaskAndThePartAroundItWithABorderInsideTheImage)
{
    cv::Mat masked;
    ed_gui_server::MeasurementRegions regions = measurementImages(rgb, mask, 5, masked);
    EXPECT_EQ(cv::Rect(10, 20, 10, 10), regions.mask);
    EXPECT_EQ(cv::Rect(5, 15, 20, 20), regions.around);  // regression: the last row and column were cut off
    EXPECT_EQ(cv::Rect(0, 0, 640, 480), measurementImages(rgb, mask, 1000, masked).around);  // clipped to the image
    EXPECT_EQ(cv::Rect(0, 0, 640, 480), measurementImages(rgb, mask, -1, masked).around);    // WHOLE_IMAGE
}

TEST_F(MeasurementImages, AnEmptyMaskHasNoRegions)
{
    cv::Mat masked;
    ed_gui_server::MeasurementRegions regions = measurementImages(rgb, ed::ImageMask(640, 480), 5, masked);
    EXPECT_TRUE(regions.mask.empty() && regions.around.empty());
}

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
