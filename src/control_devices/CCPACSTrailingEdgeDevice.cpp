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

#include "CCPACSTrailingEdgeDevice.h"
#include "CCPACSControlSurfaces.h"
#include "generated/CPACSControlSurfacePath.h"
#include "generated/CPACSControlSurfaceStep.h"
#include "CTiglControlSurfaceTransformation.h"
#include "CTiglFusePlane.h"
#include "ControlSurfaceDeviceHelper.h"
#include "generated/CPACSControlSurfaceHingePoint.h"
#include "CBooleanOperTools.h"
#include "CNamedShape.h"

#include "tiglcommonfunctions.h"
#include "tiglmathfunctions.h"
#include "tigletaxsifunctions.h"

// TODO: Replace by TiGL function
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRep_Builder.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>

#include <algorithm>

namespace tigl
{

CCPACSTrailingEdgeDevice::CCPACSTrailingEdgeDevice(CCPACSTrailingEdgeDevices* parent, CTiglUIDManager* uidMgr)
    : generated::CPACSTrailingEdgeDevice(parent, uidMgr)
    , CTiglAbstractGeometricComponent()
    , m_hingePoints(*this, &CCPACSTrailingEdgeDevice::ComputeHingePoints)
    , m_cutoutShape(*this, &CCPACSTrailingEdgeDevice::ComputeCutoutShape)
    , m_flapShape(*this, &CCPACSTrailingEdgeDevice::ComputeFlapShape)
    , m_type(TRAILING_EDGE_DEVICE)
{
}

void CCPACSTrailingEdgeDevice::ReadCPACS(const TixiDocumentHandle& tixiHandle, const std::string& xpath)
{
    CPACSTrailingEdgeDevice::ReadCPACS(tixiHandle, xpath);

    m_currentControlParam = Clamp(0., GetMinControlParameter(), GetMaxControlParameter());
}

void CCPACSTrailingEdgeDevice::SetParentUID(const std::string& value)
{
    if (value == GetParentUID()) {
        return;
    }

    const std::string oldUID = GetParentUID();
    try {
        generated::CPACSTrailingEdgeDevice::SetParentUID(value);
        GetParentDevice();
    }
    catch (...) {
        // Do not leave the device stuck with an invalid parent that prevents
        // a later call from repairing it.
        generated::CPACSTrailingEdgeDevice::SetParentUID(oldUID);
        InvalidateHierarchy();
        throw;
    }
    InvalidateHierarchy();
}

// get short name for loft
std::string CCPACSTrailingEdgeDevice::GetShortName() const
{
    const CCPACSTrailingEdgeDevices* devices = GetParent();

    std::string tmp = devices->GetParent()->GetParent()->GetShortName();

    size_t idx = IndexFromUid(devices->GetTrailingEdgeDevices(), GetUID());
    if (idx < devices->GetTrailingEdgeDevices().size()) {
        std::stringstream shortName;
        if (m_type == TRAILING_EDGE_DEVICE) {
            shortName << tmp << "TED" << idx;
        }
        return shortName.str();
    }
    else {
        return "UNKNOWN";
    }
}

gp_Pnt CCPACSTrailingEdgeDevice::GetInnerHingePoint() const
{
    return Wing().GetTransformation().getTransformationMatrix().Transform(m_hingePoints->inner);
}

gp_Pnt CCPACSTrailingEdgeDevice::GetOuterHingePoint() const
{
    return Wing().GetTransformation().getTransformationMatrix().Transform(m_hingePoints->outer);
}

gp_Trsf CCPACSTrailingEdgeDevice::GetOwnFlapTransform() const
{
    return GetPath().GetSteps().GetTransformation(m_currentControlParam, GetInnerHingePoint(), GetOuterHingePoint());
}

gp_Trsf CCPACSTrailingEdgeDevice::GetFlapTransform() const
{
    ValidateHierarchy();
    return GetFlapTransformRecursive();
}

gp_Trsf CCPACSTrailingEdgeDevice::GetFlapTransformRecursive() const
{
    const gp_Trsf ownTransform = GetOwnFlapTransform();
    const CCPACSTrailingEdgeDevice* parent = GetParentDevice();
    if (parent) {
        // Apply the device's own deflection first, followed by its ancestors.
        return parent->GetFlapTransformRecursive() * ownTransform;
    }
    return ownTransform;
}

void CCPACSTrailingEdgeDevice::ValidateHierarchy() const
{
    std::vector<const CCPACSTrailingEdgeDevice*> ancestry;
    ValidateHierarchy(ancestry);
}

void CCPACSTrailingEdgeDevice::ValidateHierarchy(std::vector<const CCPACSTrailingEdgeDevice*>& ancestry) const
{
    if (std::find(ancestry.begin(), ancestry.end(), this) != ancestry.end()) {
        throw CTiglError("Cyclic parentUID hierarchy detected at trailing edge device '" + GetUID() + "'.");
    }

    ancestry.push_back(this);
    if (const CCPACSTrailingEdgeDevice* parent = GetParentDevice()) {
        parent->ValidateHierarchy(ancestry);
    }
    ancestry.pop_back();
}

const CCPACSTrailingEdgeDevice* CCPACSTrailingEdgeDevice::GetParentDevice() const
{
    // Root devices have historically been attached through their XML containment.
    // Keep that behavior for stale or miscased root parentUIDs found in existing
    // CPACS files, and only override it when the reference resolves to another TED.
    if (!m_uidMgr->IsUIDRegistered(GetParentUID()) || !m_uidMgr->IsType<CCPACSTrailingEdgeDevice>(GetParentUID())) {
        return nullptr;
    }

    const auto& parent = m_uidMgr->ResolveObject<CCPACSTrailingEdgeDevice>(GetParentUID());
    if (&ComponentSegment(parent) != &ComponentSegment(*this)) {
        throw CTiglError("Parent trailing edge device '" + GetParentUID() + "' of '" + GetUID() +
                         "' belongs to a different component segment.");
    }
    if (&parent == this) {
        throw CTiglError("Trailing edge device '" + GetUID() + "' cannot be its own parent.");
    }
    return &parent;
}

std::vector<const CCPACSTrailingEdgeDevice*> CCPACSTrailingEdgeDevice::GetChildDevices() const
{
    std::vector<const CCPACSTrailingEdgeDevice*> children;
    const auto& devices = GetParent()->GetTrailingEdgeDevices();
    for (const auto& device : devices) {
        if (device->GetParentUID() != GetUID()) {
            continue;
        }
        if (device->GetParentDevice() != this) {
            throw CTiglError("Could not resolve parent of trailing edge device '" + device->GetUID() + "'.");
        }
        children.push_back(device.get());
    }
    return children;
}

double CCPACSTrailingEdgeDevice::GetMinControlParameter() const
{
    return GetPath().GetSteps().GetSteps().front()->GetControlParameter();
}

double CCPACSTrailingEdgeDevice::GetMaxControlParameter() const
{
    return GetPath().GetSteps().GetSteps().back()->GetControlParameter();
}

double CCPACSTrailingEdgeDevice::GetControlParameter() const
{
    return m_currentControlParam;
}

void CCPACSTrailingEdgeDevice::SetControlParameter(const double param)
{
    // clamp currentControlParam to minimum and maximum values
    double new_param = Clamp(param, GetMinControlParameter(), GetMaxControlParameter());

    if (fabs(new_param - m_currentControlParam) > 1e-6) {
        m_currentControlParam = new_param;
        // make sure the wing gets relofted with flaps
        Invalidate();
    }
}

void CCPACSTrailingEdgeDevice::Invalidate()
{
    CCPACSWing& wing = Wing();
    wing.SetBuildFlaps(true);
    wing.GetConfiguration().AircraftFusingAlgo()->Invalidate();
}

void CCPACSTrailingEdgeDevice::ClearGeometryCache() const
{
    m_hingePoints.clear();
    m_cutoutShape.clear();
    m_flapShape.clear();
    Reset();
}

void CCPACSTrailingEdgeDevice::InvalidateHierarchy()
{
    CCPACSWing& wing = Wing();

    // Any device can be an ancestor or descendant after reparenting. Clear all
    // TED caches so no cached shape path can bypass hierarchy validation or
    // retain cutouts from the old hierarchy.
    for (int i = 1; i <= wing.GetComponentSegmentCount(); ++i) {
        const auto& componentSegment = wing.GetComponentSegment(i);
        if (!componentSegment.GetControlSurfaces() || !componentSegment.GetControlSurfaces()->GetTrailingEdgeDevices()) {
            continue;
        }
        for (const auto& device : componentSegment.GetControlSurfaces()->GetTrailingEdgeDevices()->GetTrailingEdgeDevices()) {
            device->ClearGeometryCache();
        }
    }

    wing.Invalidate(GetUID());
    wing.SetBuildFlaps(true);
    wing.GetConfiguration().AircraftFusingAlgo()->Invalidate();
}

const CCPACSWingComponentSegment& ComponentSegment(const CCPACSTrailingEdgeDevice& self)
{
    return *self.GetParent()->GetParent()->GetParent();
}

CCPACSWingComponentSegment& ComponentSegment(CCPACSTrailingEdgeDevice& self)
{
    return const_cast<CCPACSWingComponentSegment&>(ComponentSegment(const_cast<const CCPACSTrailingEdgeDevice&>(self)));
}

const CCPACSWing& CCPACSTrailingEdgeDevice::Wing() const
{
    return *ComponentSegment(*this).GetParent()->GetParent();
}

CCPACSWing& CCPACSTrailingEdgeDevice::Wing()
{
    return const_cast<CCPACSWing&>(const_cast<const CCPACSTrailingEdgeDevice*>(this)->Wing());
}

void CCPACSTrailingEdgeDevice::ComputeHingePoints(CCPACSTrailingEdgeDevice::HingePoints& hingePoints) const
{
   
    hingePoints.inner = ControlSurfaceDeviceHelper::calc_hinge_point(
        GetPath().GetInnerHingePoint(), 
        GetOuterShape().GetInnerBorder().GetEtaLE(),
        ComponentSegment(*this),
        m_uidMgr,
        "inner"
    );
    hingePoints.outer = ControlSurfaceDeviceHelper::calc_hinge_point(
        GetPath().GetOuterHingePoint(),  
        GetOuterShape().GetOuterBorder().GetEtaLE(),
        ComponentSegment(*this),
        m_uidMgr,
        "outer"
    );
}

void CCPACSTrailingEdgeDevice::ComputeCutoutShape(PNamedShape& shape) const
{

    if (!GetWingCutOut()) {
        shape = GetOuterShape().CutoutShape(
                    ComponentSegment(*this).GetWing().GetWingCleanShape(),
                    GetNormalOfControlSurfaceDevice());
    }
    else {
        shape = GetWingCutOut()->GetLoft(
                    ComponentSegment(*this).GetWing().GetWingCleanShape(),
                    GetOuterShape(),
                    GetNormalOfControlSurfaceDevice());
    }
    
}

void CCPACSTrailingEdgeDevice::ComputeFlapShape(PNamedShape& shape) const
{
    ValidateHierarchy();
    shape = GetOuterShape().GetLoft(Wing().GetWingCleanShape(), GetNormalOfControlSurfaceDevice());

    const auto children = GetChildDevices();
    if (!children.empty()) {
        TopTools_ListOfShape objects;
        TopTools_ListOfShape tools;
        std::vector<PNamedShape> childCutouts;

        objects.Append(shape->Shape());
        for (const auto* child : children) {
            PNamedShape cutout = child->GetCutOutShape();
            if (!cutout) {
                throw CTiglError("Could not build cutout of child trailing edge device '" + child->GetUID() + "'.");
            }
            tools.Append(cutout->Shape());
            childCutouts.push_back(cutout);
        }

        BRepAlgoAPI_Cut cutter;
        cutter.SetArguments(objects);
        cutter.SetTools(tools);
        cutter.Build();
        if (!cutter.IsDone()) {
            throw CTiglError("Error cutting child control surfaces from trailing edge device '" + GetUID() + "'.");
        }

        const bool rebuildSolid = shape->Shape().ShapeType() == TopAbs_SOLID;
        PNamedShape cutCompound(new CNamedShape(cutter.Shape(), shape->Name(), shape->ShortName()));
        CBooleanOperTools::MapFaceNamesAfterBOP(cutter, shape, cutCompound);
        for (const auto& cutout : childCutouts) {
            CBooleanOperTools::MapFaceNamesAfterBOP(cutter, cutout, cutCompound);
        }

        PNamedShape cutShape = cutCompound;
        if (rebuildSolid) {
            TopTools_IndexedMapOfShape solidMap;
            TopExp::MapShapes(cutCompound->Shape(), TopAbs_SOLID, solidMap);

            if (solidMap.Extent() == 1) {
                // Preserve the original solid shape type expected by
                // solid-only API consumers.
                cutShape = PNamedShape(new CNamedShape(TopoDS::Solid(solidMap(1)), shape->Name(), shape->ShortName()));
                CBooleanOperTools::AppendNamesToShape(cutCompound, cutShape);
            }
            else if (solidMap.Extent() > 1) {
                // A cut can split the parent into disconnected solids. These
                // cannot be represented by one valid TopoDS_Solid.
                TopoDS_Compound compound;
                BRep_Builder builder;
                builder.MakeCompound(compound);
                for (int isolid = 1; isolid <= solidMap.Extent(); ++isolid) {
                    builder.Add(compound, solidMap(isolid));
                }
                cutShape = PNamedShape(new CNamedShape(compound, shape->Name(), shape->ShortName()));
                CBooleanOperTools::AppendNamesToShape(cutCompound, cutShape);
            }
            else {
                // Some OCCT versions return shells instead of solids. Only
                // rebuild when a single shell gives an unambiguous result.
                TopTools_IndexedMapOfShape shellMap;
                TopExp::MapShapes(cutCompound->Shape(), TopAbs_SHELL, shellMap);
                if (shellMap.Extent() != 1) {
                    throw CTiglError("Cutting child control surfaces did not produce an unambiguous solid result for '" +
                                     GetUID() + "'.");
                }

                BRepBuilderAPI_MakeSolid solidMaker;
                solidMaker.Add(TopoDS::Shell(shellMap(1)));
                const TopoDS_Solid solid = solidMaker.Solid();
                if (solid.IsNull()) {
                    throw CTiglError("Could not rebuild solid trailing edge device '" + GetUID() + "'.");
                }
                cutShape = PNamedShape(new CNamedShape(solid, shape->Name(), shape->ShortName()));
                CBooleanOperTools::MapFaceNamesAfterBOP(solidMaker, cutCompound, cutShape);
            }
        }
        shape = cutShape;
    }

    shape->SetName(GetUID().c_str());
}

gp_Vec CCPACSTrailingEdgeDevice::GetNormalOfControlSurfaceDevice() const
{
    return ControlSurfaceDeviceHelper::GetNormalOfControlSurfaceDevice(ComponentSegment(*this));
}

TiglControlSurfaceType CCPACSTrailingEdgeDevice::GetType() const
{
    return m_type;
}

std::string CCPACSTrailingEdgeDevice::GetDefaultedUID() const
{
    return GetUID();
}

TiglGeometricComponentType CCPACSTrailingEdgeDevice::GetComponentType() const
{
    return TIGL_COMPONENT_CONTROL_SURFACE_DEVICE;
}

TiglGeometricComponentIntent CCPACSTrailingEdgeDevice::GetComponentIntent() const
{
    return TIGL_INTENT_OUTER_AERO_SURFACE | TIGL_INTENT_PHYSICAL;
}

// Use symmetry from the parent wing
TiglSymmetryAxis CCPACSTrailingEdgeDevice::GetSymmetryAxis() const
{
    return Wing().GetSymmetryAxis();
}

PNamedShape CCPACSTrailingEdgeDevice::GetCutOutShape(void) const
{
    ValidateHierarchy();
    return *m_cutoutShape;
}

PNamedShape CCPACSTrailingEdgeDevice::GetFlapShape() const
{
    ValidateHierarchy();
    return *m_flapShape;
}

PNamedShape CCPACSTrailingEdgeDevice::GetLoft() const
{
    ValidateHierarchy();
    return CTiglAbstractGeometricComponent::GetLoft();
}

PNamedShape CCPACSTrailingEdgeDevice::GetTransformedFlapShape() const
{
    return ControlSurfaceDeviceHelper::GetTransformedFlapShape(GetFlapShape()->DeepCopy(), GetFlapTransform());
}

PNamedShape CCPACSTrailingEdgeDevice::BuildLoft() const
{
    return GetFlapShape();
}

} // namespace tigl
