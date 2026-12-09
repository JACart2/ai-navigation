#include <mp2p_icp_filters/FilterBase.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/system/os.h>

namespace
{
class KeyframeInput : public mrpt::maps::CSimplePointsMap
{
public:
    mrpt::maps::CPointsMap::Ptr cloud;
    std::optional<const mrpt::poses::CPose3D> pose;

protected:
    bool internal_insertObservation(const mrpt::obs::CObservation& observation,
        const std::optional<const mrpt::poses::CPose3D>& robotPose) override
    {
        cloud = dynamic_cast<const mrpt::obs::CObservationPointCloud&>(observation).pointcloud;
        pose.emplace(robotPose.value());
        return true;
    }
};
}  // namespace

int main(int argc, char** argv)
{
    ASSERT_(argc == 2 && mrpt::system::loadPluginModule(argv[1]));
    const auto config = mrpt::containers::yaml::FromText(R"(
- class_name: post_processing::FilterKeyframeMerge
  params:
    input_pointcloud_layer: source
    target_layer: localmap
    robot_pose: [robot_x, -5, 2, 2.356194490192345, 0.2, -0.1]
)");
    const auto filters = mp2p_icp_filters::filter_pipeline_from_yaml(config);
    mp2p_icp::ParameterSource parameters;
    filters.front()->attachToParameterSource(parameters);
    parameters.updateVariable("robot_x", 12);
    parameters.realize();

    const mrpt::poses::CPose3D pose(12, -5, 2, 2.356194490192345, 0.2, -0.1);
    const mrpt::math::TPoint3D localPoint{-4, 1, 2};
    const mrpt::math::TPoint3D localView{1, 0, 0};
    const auto mapPoint = pose.composePoint(localPoint);
    const auto mapView = pose.rotateVector(localView);
    auto source = mrpt::maps::CGenericPointsMap::Create();
    for (const auto* field : {"view_x", "view_y", "view_z", "intensity"})
        source->registerField_float(field);
    source->resize(1);
    source->setPointFast(0, mapPoint.x, mapPoint.y, mapPoint.z);
    source->setPointField_float(0, "view_x", mapView.x);
    source->setPointField_float(0, "view_y", mapView.y);
    source->setPointField_float(0, "view_z", mapView.z);
    source->setPointField_float(0, "intensity", 12.5f);

    auto target = std::make_shared<KeyframeInput>();
    mp2p_icp::metric_map_t map;
    map.layers = {{"source", source}, {"localmap", target}};
    mp2p_icp_filters::apply_filter_pipeline(filters, map);

    ASSERT_(target->cloud && target->cloud->size() == 1);
    mrpt::math::TPoint3D point;
    target->cloud->getPoint(0, point);
    ASSERT_((point - localPoint).norm() < 1e-5);
    ASSERT_((target->pose->composePoint(localPoint) - mapPoint).norm() < 1e-9);
    ASSERT_NEAR_(target->cloud->getPointsBufferRef_float_field("view_x")->at(0), 1, 1e-6);
    ASSERT_NEAR_(target->cloud->getPointsBufferRef_float_field("view_y")->at(0), 0, 1e-6);
    ASSERT_NEAR_(target->cloud->getPointsBufferRef_float_field("view_z")->at(0), 0, 1e-6);
    ASSERT_EQUAL_(target->cloud->getPointsBufferRef_float_field("intensity")->at(0), 12.5f);
    source->getPoint(0, point);
    ASSERT_((point - mapPoint).norm() < 1e-5);
    ASSERT_NEAR_(source->getPointsBufferRef_float_field("view_x")->at(0), mapView.x, 1e-6);

    const auto accumulateConfig = mrpt::containers::yaml::FromText(R"(
- class_name: post_processing::FilterAccumulateKeyframe
  params:
    input_pointcloud_layer: source
    target_layer: localmap
    input_layer_in_local_coordinates: true
    robot_pose: [12, -5, 2, 2.356194490192345, 0.2, -0.1]
)");
    const auto accumulate = mp2p_icp_filters::filter_pipeline_from_yaml(accumulateConfig);
    accumulate.front()->attachToParameterSource(parameters);
    parameters.realize();
    map.layers["source"] = target->cloud;
    mp2p_icp_filters::apply_filter_pipeline(accumulate, map);
    mp2p_icp_filters::apply_filter_pipeline(accumulate, map);
    const auto consolidated = map.point_layer("post_processing_consolidated_points");
    ASSERT_EQUAL_(consolidated->size(), 2);
    consolidated->getPoint(1, point);
    ASSERT_((point - mapPoint).norm() < 1e-5);
    ASSERT_NEAR_(consolidated->getPointsBufferRef_float_field("view_x")->at(1), mapView.x, 1e-6);
    ASSERT_NEAR_(consolidated->getPointsBufferRef_float_field("view_y")->at(1), mapView.y, 1e-6);
    ASSERT_NEAR_(consolidated->getPointsBufferRef_float_field("view_z")->at(1), mapView.z, 1e-6);
    ASSERT_EQUAL_(consolidated->getPointsBufferRef_float_field("intensity")->at(1), 12.5f);
}
