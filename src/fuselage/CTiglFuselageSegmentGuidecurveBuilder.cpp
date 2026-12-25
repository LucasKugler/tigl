/*
* Copyright (C) 2017 German Aerospace Center (DLR/SC)
*
* Created: 2017-08-21 Martin Siggel <Martin.Siggel@dlr.de>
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

#include "CTiglFuselageSegmentGuidecurveBuilder.h"

#include "CCPACSFuselage.h"
#include "CCPACSFuselageSegment.h"
#include "CCPACSGuideCurveProfile.h"
#include "CCPACSConfiguration.h"
#include "CCPACSGuideCurveAlgo.h"
#include "CCPACSFuselageProfileGetPointAlgo.h"
#include "generated/CPACSMultiSegmentShape.h"

#include "tiglcommonfunctions.h"

namespace tigl
{

CTiglFuselageSegmentGuidecurveBuilder::CTiglFuselageSegmentGuidecurveBuilder(CCPACSFuselageSegment &segment)
    : m_segment(segment)
{
}

CTiglFuselageSegmentGuidecurveBuilder::~CTiglFuselageSegmentGuidecurveBuilder()
{
}

std::vector<gp_Pnt> CTiglFuselageSegmentGuidecurveBuilder::BuildGuideCurvePnts(const CCPACSGuideCurve * guideCurve) const
{
    assert(guideCurve);

    // get start and end profile
    CTiglFuselageConnection& startConnection = m_segment.GetStartConnection();
    CCPACSFuselageProfile& startProfile = startConnection.GetProfile();
    CTiglFuselageConnection& endConnection = m_segment.GetEndConnection();
    CCPACSFuselageProfile& endProfile   = endConnection.GetProfile();

    // get wire and close it if the profile is not mirror symmetric
    TopoDS_Wire startWire = startProfile.GetWire(!startProfile.GetMirrorSymmetry());
    TopoDS_Wire endWire   = endProfile.GetWire(!endProfile.GetMirrorSymmetry());

    // Multi-segment shapes are lofted in local coordinates by
    // CTiglElementGeometryBuilder. Keep their guides in that same coordinate
    // system; the caller applies the component transformation to the final loft.
    CTiglTransformation parentTransformation;
    if (!m_segment.GetParent()->IsParent<CCPACSMultiSegmentShape>()) {
        parentTransformation = m_segment.GetParent()->GetParentComponent()->GetTransformationMatrix();
    }

    // get profile wires in the coordinate system used by the loft
    startWire = TopoDS::Wire(transformFuselageProfileGeometry(parentTransformation, startConnection, startWire));
    endWire   = TopoDS::Wire(transformFuselageProfileGeometry(parentTransformation, endConnection, endWire));

    // put wires into container for guide curve algo
    TopTools_SequenceOfShape startWireContainer;
    startWireContainer.Append(startWire);
    TopTools_SequenceOfShape endWireContainer;
    endWireContainer.Append(endWire);

    // get chord lengths for inner profile in the loft coordinate system
    TopoDS_Wire innerChordLineWire = TopoDS::Wire(transformFuselageProfileGeometry(parentTransformation, startConnection, startProfile.GetDiameterWire()));
    TopoDS_Wire outerChordLineWire = TopoDS::Wire(transformFuselageProfileGeometry(parentTransformation, endConnection, endProfile.GetDiameterWire()));
    double innerScale = GetLength(innerChordLineWire);
    double outerScale = GetLength(outerChordLineWire);


    // get relative circumference or parameter value of inner profile (depending on chosen CPACS node)
    double fromDefinitionValue = guideCurve->GetFromDefinitionValue();
    // get relative circumference or parameter value of outer profile (depending on chosen CPACS node)
    double toDefinitionValue = guideCurve->GetToDefinitionValue();

    // get guide curve profile UID
    std::string guideCurveProfileUID = guideCurve->GetGuideCurveProfileUID();

    // decide whether the guide curve's starting point is defined based on circumference or parameter
    CCPACSGuideCurve::FromOrToDefinition fromDefinition = guideCurve->GetFromDefinition();
    // decide whether the guide curve's end point is defined based on circumference or parameter
    CCPACSGuideCurve::FromOrToDefinition toDefinition = guideCurve->GetToDefinition();
    if (toDefinition == CCPACSGuideCurve::FromOrToDefinition::UID) {
        throw CTiglError("CTiglFuselageSegmentGuidecurveBuilder::BuildGuideCurvePnts(): toDefinition must not be UID", TIGL_NOT_FOUND);
    }

    // get guide curve profile
    CCPACSConfiguration const& config = m_segment.GetParent()->GetConfiguration();
    CCPACSGuideCurveProfile const& guideCurveProfile = config.GetGuideCurveProfile(guideCurveProfileUID);

    auto& profilePoints = guideCurveProfile.GetGuideCurveProfilePoints();
    if (profilePoints.size() > 0 && profilePoints[0].y < 1e-14) {
        throw CTiglError("Wrong CPACS Definition: First guidecurve profile points should have a y component > 0.\n.");
    }
    if (profilePoints.size() > 0 && profilePoints.back().y > 1 - 1e-14) {
        throw CTiglError("Wrong CPACS Definition: Last guidecurve profile points should have a y component < 1.\n.");
    }

    // get local x-direction for the guide curve
    gp_Dir rxDir = gp_Dir(0., 0., 1.);
    if (guideCurve->GetRXDirection()) {
        rxDir.SetX(guideCurve->GetRXDirection()->GetX());
        rxDir.SetY(guideCurve->GetRXDirection()->GetY());
        rxDir.SetZ(guideCurve->GetRXDirection()->GetZ());
    }


    // construct guide curve algorithm
    std::vector<gp_Pnt> guideCurvePnts = CCPACSGuideCurveAlgo<CCPACSFuselageProfileGetPointAlgo> (startWireContainer,
                                                                                                  endWireContainer,
                                                                                                  fromDefinitionValue,
                                                                                                  toDefinitionValue,
                                                                                                  innerScale,
                                                                                                  outerScale,
                                                                                                  rxDir,
                                                                                                  guideCurveProfile,
                                                                                                  fromDefinition,
                                                                                                  toDefinition);
    return guideCurvePnts;
}

} // namespace tigl
