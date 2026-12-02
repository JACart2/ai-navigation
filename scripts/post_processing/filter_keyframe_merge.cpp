#include <mp2p_icp_filters/FilterMerge.h>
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
}  // namespace post_processing

IMPLEMENTS_MRPT_OBJECT(FilterKeyframeMerge, mp2p_icp_filters::FilterMerge, post_processing)

MRPT_INITIALIZER(register_post_processing_filters)
{
    mrpt::rtti::registerClass(CLASS_ID(post_processing::FilterKeyframeMerge));
}
