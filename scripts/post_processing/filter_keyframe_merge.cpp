#include <mola_metric_maps/KeyframePointCloudMap.h>
#include <mp2p_icp_filters/FilterMerge.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/core/initializer.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/rtti/CObject.h>

namespace post_processing
{
// sm2mm generates map-frame clouds. A keyframe stores its XYZ and all three
// view-direction components in the keyframe frame, plus its map-frame pose.
class FilterKeyframeMerge : public mp2p_icp_filters::FilterMerge
{
    DEFINE_MRPT_OBJECT(FilterKeyframeMerge, post_processing)

public:
    void filter(mp2p_icp::metric_map_t& map) const override
    {
        if (params.input_layer_in_local_coordinates)
        {
            FilterMerge::filter(map);
            return;
        }
        checkAllParametersAreRealized();
        const auto source = std::dynamic_pointer_cast<mrpt::maps::CPointsMap>(
            map.layers.at(params.input_pointcloud_layer));
        ASSERTMSG_(source, "FilterKeyframeMerge requires a point-cloud input layer");
        if (source->empty()) return;

        auto local = std::dynamic_pointer_cast<mrpt::maps::CPointsMap>(source->duplicateGetSmartPtr());
        const auto pose = mrpt::poses::CPose3D(params.robot_pose);
        const auto inverse = -pose;
        auto* viewX = local->getPointsBufferRef_float_field("view_x");
        auto* viewY = local->getPointsBufferRef_float_field("view_y");
        auto* viewZ = local->getPointsBufferRef_float_field("view_z");
        const bool hasViews = viewX && viewY && viewZ;
        ASSERTMSG_(hasViews || (!viewX && !viewY && !viewZ), "Incomplete view-direction fields");
        if (hasViews)
        {
            ASSERT_(viewX->size() == local->size() && viewY->size() == local->size() &&
                    viewZ->size() == local->size());
        }

        // Transform the two fields explicitly. MRPT releases differ in how
        // insertAnotherMap() handles registered direction fields.
        for (size_t i = 0; i < local->size(); ++i)
        {
            float x, y, z;
            local->getPointFast(i, x, y, z);
            inverse.composePoint(x, y, z, x, y, z);
            local->setPointFast(i, x, y, z);
            if (hasViews)
            {
                const auto direction = inverse.rotateVector({(*viewX)[i], (*viewY)[i], (*viewZ)[i]});
                (*viewX)[i] = static_cast<float>(direction.x);
                (*viewY)[i] = static_cast<float>(direction.y);
                (*viewZ)[i] = static_cast<float>(direction.z);
            }
        }
        local->mark_as_modified();

        mrpt::obs::CObservationPointCloud observation;
        observation.pointcloud = local;
        ASSERTMSG_(map.layers.at(params.target_layer)->insertObservation(observation, pose),
                   "Keyframe insertion failed");
    }
};
// sm2mm retains this layer between frames. The final filter inserts it once.
constexpr auto consolidatedLayer = "post_processing_consolidated_points";

class FilterAccumulateKeyframe : public mp2p_icp_filters::FilterMerge
{
    DEFINE_MRPT_OBJECT(FilterAccumulateKeyframe, post_processing)

public:
    void filter(mp2p_icp::metric_map_t& map) const override
    {
        checkAllParametersAreRealized();
        const auto source = map.point_layer(params.input_pointcloud_layer);
        if (source->empty()) return;

        auto& layer = map.layers[consolidatedLayer];
        if (!layer) layer = mrpt::maps::CGenericPointsMap::Create();
        const auto points = std::dynamic_pointer_cast<mrpt::maps::CGenericPointsMap>(layer);
        ASSERT_(points);
        points->registerPointFieldsFrom(*source);
        const auto ctx = points->prepareForInsertPointsFrom(*source);
        const auto start = points->size();
        for (size_t i = 0; i < source->size(); ++i) points->insertPointFrom(i, ctx);

        // The default pipeline supplies ENU positions and directions directly.
        if (params.input_layer_in_local_coordinates)
        {
            const auto pose = mrpt::poses::CPose3D(params.robot_pose);
            auto* viewX = points->getPointsBufferRef_float_field("view_x");
            auto* viewY = points->getPointsBufferRef_float_field("view_y");
            auto* viewZ = points->getPointsBufferRef_float_field("view_z");
            ASSERT_((viewX && viewY && viewZ) || (!viewX && !viewY && !viewZ));
            for (size_t i = start; i < points->size(); ++i)
            {
                float x, y, z;
                points->getPointFast(i, x, y, z);
                pose.composePoint(x, y, z, x, y, z);
                points->setPointFast(i, x, y, z);
                if (viewX)
                {
                    const auto direction = pose.rotateVector({(*viewX)[i], (*viewY)[i], (*viewZ)[i]});
                    (*viewX)[i] = direction.x;
                    (*viewY)[i] = direction.y;
                    (*viewZ)[i] = direction.z;
                }
            }
        }
        points->mark_as_modified();
    }
};

class FilterFinalizeConsolidation : public mp2p_icp_filters::FilterMerge
{
    DEFINE_MRPT_OBJECT(FilterFinalizeConsolidation, post_processing)

public:
    void filter(mp2p_icp::metric_map_t& map) const override
    {
        const auto target = std::dynamic_pointer_cast<mola::KeyframePointCloudMap>(
            map.layers.at(params.target_layer));
        ASSERTMSG_(target && target->isEmpty(), "Consolidation requires an empty keyframe map");
        mrpt::obs::CObservationPointCloud observation;
        observation.pointcloud = map.point_layer(params.input_pointcloud_layer);
        ASSERTMSG_(!observation.pointcloud->empty(), "No points to consolidate");
        ASSERTMSG_(target->insertObservation(observation, mrpt::poses::CPose3D::Identity()),
                   "Consolidated keyframe insertion failed");
        ASSERT_EQUAL_(target->point_count(), observation.pointcloud->size());
        map.layers.erase(params.input_pointcloud_layer);
    }
};
}  // namespace post_processing

IMPLEMENTS_MRPT_OBJECT(FilterKeyframeMerge, mp2p_icp_filters::FilterMerge, post_processing)

IMPLEMENTS_MRPT_OBJECT(FilterAccumulateKeyframe, mp2p_icp_filters::FilterMerge, post_processing)
IMPLEMENTS_MRPT_OBJECT(FilterFinalizeConsolidation, mp2p_icp_filters::FilterMerge, post_processing)

MRPT_INITIALIZER(register_post_processing_filters)
{
    mrpt::rtti::registerClass(CLASS_ID(post_processing::FilterKeyframeMerge));
    mrpt::rtti::registerClass(CLASS_ID(post_processing::FilterAccumulateKeyframe));
    mrpt::rtti::registerClass(CLASS_ID(post_processing::FilterFinalizeConsolidation));
}
