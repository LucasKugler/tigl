#pragma once
/*
* Copyright (C) 2018 German Aerospace Center (DLR/SC)
*
* Created: 2018 Martin Siggel <Martin.Siggel@dlr.de>
*
* Licensed under the Apache License, Version 2.0 (the "License");
* you may not use this file except in compliance with the License.
* You may obtain a copy of the License at
*
*     http://www.apache.org/licenses/LICENSE-2.0
*
* Unless required by applicable law or agreed to in writing, software
* distributed under the License is distributed on an "AS IS" BASIS,
* WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
* See the License for the specific language governing permissions and
* limitations under the License.
*/

#include "generated/CPACSTrailingEdgeDevice.h"
#include "generated/CPACSTrailingEdgeDevices.h"

#include "CTiglAbstractGeometricComponent.h"
#include "Cache.h"
#include "tigl.h"
#include <string>
#include <vector>

namespace tigl
{

class CCPACSTrailingEdgeDevice : public generated::CPACSTrailingEdgeDevice, public CTiglAbstractGeometricComponent
{
public:
    TIGL_EXPORT CCPACSTrailingEdgeDevice(CCPACSTrailingEdgeDevices* parent, CTiglUIDManager* uidMgr);

    TIGL_EXPORT void ReadCPACS(const TixiDocumentHandle& tixiHandle, const std::string& xpath) override;
    TIGL_EXPORT void SetParentUID(const std::string& value) override;

    TIGL_EXPORT std::string GetShortName() const;

    /**
     * @brief Returns the inner point of the hinge line in global coordinates.
     *
     * The hinge line refers to the undeflected device, i.e. it does not depend
     * on the current control parameter.
     */
    TIGL_EXPORT gp_Pnt GetInnerHingePoint() const;

    /**
     * @brief Returns the outer point of the hinge line in global coordinates.
     *
     * The hinge line refers to the undeflected device, i.e. it does not depend
     * on the current control parameter.
     */
    TIGL_EXPORT gp_Pnt GetOuterHingePoint() const;

    /**
     * @brief Returns the cumulative flap transformation, including all parent devices.
     *
     * The device's own deflection is applied first, followed by the deflections
     * of its ancestors.
     */
    TIGL_EXPORT gp_Trsf GetFlapTransform() const;

    // Returns the logical parent TED, or nullptr for a root device attached through XML containment.
    // Nested devices must currently belong to the same component segment.
    TIGL_EXPORT const CCPACSTrailingEdgeDevice* GetParentDevice() const;

    // Throws CTiglError if the parent hierarchy contains a cycle or an invalid parent.
    TIGL_EXPORT void ValidateHierarchy() const;

    // Returns the direct child TEDs of this device.
    TIGL_EXPORT std::vector<const CCPACSTrailingEdgeDevice*> GetChildDevices() const;

    TIGL_EXPORT double GetMinControlParameter() const;
    TIGL_EXPORT double GetMaxControlParameter() const;

    // Get and set the current control parameter
    TIGL_EXPORT double GetControlParameter() const;
    TIGL_EXPORT void SetControlParameter(const double deflect);

    TIGL_EXPORT PNamedShape GetCutOutShape(void) const;
    TIGL_EXPORT PNamedShape GetFlapShape() const;
    TIGL_EXPORT PNamedShape GetLoft() const override;
    TIGL_EXPORT PNamedShape GetTransformedFlapShape() const;
    TIGL_EXPORT gp_Vec GetNormalOfControlSurfaceDevice() const;

    TIGL_EXPORT TiglControlSurfaceType GetType() const;

    // Interface functions from CTiglAbstractGeometricComponent
    TIGL_EXPORT std::string GetDefaultedUID() const override;
    TIGL_EXPORT TiglGeometricComponentType GetComponentType() const override;
    TIGL_EXPORT TiglGeometricComponentIntent GetComponentIntent() const override;
    
    TIGL_EXPORT TiglSymmetryAxis GetSymmetryAxis() const override;

private:
    struct HingePoints {
        gp_Pnt inner;
        gp_Pnt outer;
    };

    Cache<HingePoints, CCPACSTrailingEdgeDevice> m_hingePoints;
    Cache<PNamedShape, CCPACSTrailingEdgeDevice> m_cutoutShape;
    Cache<PNamedShape, CCPACSTrailingEdgeDevice> m_flapShape;
    TiglControlSurfaceType m_type;
    double m_currentControlParam;

    PNamedShape BuildLoft() const override;
    gp_Trsf GetOwnFlapTransform() const;
    gp_Trsf GetFlapTransformRecursive() const;
    void ValidateHierarchy(std::vector<const CCPACSTrailingEdgeDevice*>& ancestry) const;
    void ClearGeometryCache() const;
    void InvalidateHierarchy();
    void ComputeHingePoints(HingePoints&) const;
    void ComputeCutoutShape(PNamedShape&) const;
    void ComputeFlapShape(PNamedShape&) const;
    void Invalidate();

    const CCPACSWing& Wing() const;
    CCPACSWing& Wing();
};

TIGL_EXPORT const CCPACSWingComponentSegment& ComponentSegment(const CCPACSTrailingEdgeDevice&);
TIGL_EXPORT CCPACSWingComponentSegment& ComponentSegment(CCPACSTrailingEdgeDevice&);

} // namespace tigl
