/*
* Copyright (C) 2018 German Aerospace Center (DLR/SC)
*
* Created: 2019-01-31 Jan Kleinert <jan.kleinert@dlr.de>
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

#include "CCPACSEnginePosition.h"
#include "CCPACSAircraftModel.h"
#include "CCPACSConfiguration.h"
#include "CCPACSEnginePositions.h"
#include "CCPACSRotorcraftModel.h"
#include "CNamedShape.h"
#include "CTiglElementGeometryBuilder.h"
#include "CTiglEngineNacelleBuilder.h"
#include "CTiglError.h"
#include "CTiglUIDManager.h"
#include "CCPACSEngine.h"
#include "generated/CPACSEngineMultiSectionNacelleGeometry.h"
#include "CCPACSEngineNacelleDefinition.h"
#include "CCPACSEngineNacelleSelection.h"
#include "CCPACSEngineNacelles.h"
#include "generated/CPACSEnginePolarNacelleGeometry.h"

#include <Standard_Failure.hxx>

namespace tigl {
namespace {

struct SelectedNacelle {
    const CCPACSEngineNacelle* directPolar = nullptr;
    const CCPACSEnginePolarNacelleGeometry* polar = nullptr;
    const CCPACSEngineMultiSectionNacelleGeometry* multiSection = nullptr;

    bool IsNull() const
    {
        return !directPolar && !polar && !multiSection;
    }
};

SelectedNacelle FromDefinition(const CCPACSEngineNacelleDefinition& definition)
{
    if (!definition.ValidateChoices()) {
        throw CTiglError("Invalid geometry choice in nacelle definition '" + definition.GetUID() + "'", TIGL_XML_ERROR);
    }

    if (definition.GetPolarNacelle_choice1()) {
        return {nullptr, &*definition.GetPolarNacelle_choice1(), nullptr};
    }
    if (definition.GetMultiSectionNacelle_choice2()) {
        return {nullptr, nullptr, &*definition.GetMultiSectionNacelle_choice2()};
    }

    throw CTiglError("Nacelle definition '" + definition.GetUID() + "' has no geometry", TIGL_XML_ERROR);
}

SelectedNacelle ResolveNacelleUID(const CCPACSEngine& engine, const std::string& uid)
{
    if (uid.empty()) {
        throw CTiglError("Empty nacelleUID in engine '" + engine.GetUID() + "'", TIGL_UID_ERROR);
    }

    // The direct nacelle is also a valid reusable definition of this engine.
    if (engine.GetNacelle() && engine.GetNacelle()->GetUID() == uid) {
        return {&*engine.GetNacelle(), nullptr, nullptr};
    }

    // Restrict lookup to definitions owned by this engine. A global UID lookup
    // would incorrectly permit cross-engine nacelle references.
    if (engine.GetNacelles()) {
        for (const auto& definition : engine.GetNacelles()->GetNacelles()) {
            if (definition->GetUID() == uid) {
                return FromDefinition(*definition);
            }
        }
    }

    throw CTiglError("Nacelle UID '" + uid + "' is not defined by engine '" + engine.GetUID() + "'", TIGL_UID_ERROR);
}

SelectedNacelle ResolveSelection(const CCPACSEngineNacelleSelection& selection, const CCPACSEngine& engine)
{
    if (!selection.ValidateChoices()) {
        throw CTiglError("Invalid nacelle selection for engine '" + engine.GetUID() + "'", TIGL_XML_ERROR);
    }

    if (selection.GetNacelleUID_choice1()) {
        return ResolveNacelleUID(engine, *selection.GetNacelleUID_choice1());
    }
    if (selection.GetPolarNacelle_choice2()) {
        return {nullptr, &*selection.GetPolarNacelle_choice2(), nullptr};
    }
    if (selection.GetMultiSectionNacelle_choice3()) {
        return {nullptr, nullptr, &*selection.GetMultiSectionNacelle_choice3()};
    }

    throw CTiglError("Empty nacelle selection for engine '" + engine.GetUID() + "'", TIGL_XML_ERROR);
}

SelectedNacelle SelectNacelle(const CCPACSEngine& engine,
                              const boost::optional<CCPACSEngineNacelleSelection>& positionSelection)
{
    if (positionSelection) {
        return ResolveSelection(*positionSelection, engine);
    }
    if (engine.GetDefaultNacelle()) {
        return ResolveSelection(*engine.GetDefaultNacelle(), engine);
    }
    if (engine.GetNacelle()) {
        return {&*engine.GetNacelle(), nullptr, nullptr};
    }

    // A collection of variants does not implicitly select its first member.
    return {};
}

} // namespace

CCPACSEnginePosition::CCPACSEnginePosition(CCPACSEnginePositions* parent, CTiglUIDManager* uidMgr)
    : generated::CPACSEnginePosition(parent, uidMgr)
    , CTiglRelativelyPositionedComponent(&m_parentUID, &m_transformation, &m_symmetry)
{
}

std::string CCPACSEnginePosition::GetDefaultedUID() const
{
    return generated::CPACSEnginePosition::GetUID();
}

const CCPACSConfiguration& CCPACSEnginePosition::GetConfiguration() const
{
    if (m_parent->IsParent<CCPACSAircraftModel>()) {
        return m_parent->GetParent<CCPACSAircraftModel>()->GetConfiguration();
    }
    if (m_parent->IsParent<CCPACSRotorcraftModel>()) {
        return m_parent->GetParent<CCPACSRotorcraftModel>()->GetConfiguration();
    }

    throw CTiglError("Engine position '" + GetUID() + "' is not attached to a configuration", TIGL_ERROR);
}

PNamedShape CCPACSEnginePosition::GetLoft() const
{
    // Validate the current selection even when the loft is cached. Mutating
    // accessors invalidate the cache, while this check also prevents invalid
    // UID references from being hidden by previously built geometry.
    CCPACSEngine& engine = m_uidMgr->ResolveObject<CCPACSEngine>(m_engineUID);
    (void)SelectNacelle(engine, GetNacelleSelection());
    return CTiglAbstractGeometricComponent::GetLoft();
}

const Bnd_Box& CCPACSEnginePosition::GetBoundingBox() const
{
    // The base bounding-box cache accesses the loft cache directly. Resolve
    // the selection first so bounding-box queries cannot bypass validation.
    (void)GetLoft();
    return CTiglAbstractGeometricComponent::GetBoundingBox();
}

boost::optional<CCPACSEngineNacelleSelection>& CCPACSEnginePosition::GetNacelleSelection()
{
    Invalidate();
    return generated::CPACSEnginePosition::GetNacelleSelection();
}

CCPACSEngineNacelleSelection& CCPACSEnginePosition::GetNacelleSelection(CreateIfNotExistsTag tag)
{
    CCPACSEngineNacelleSelection& selection = generated::CPACSEnginePosition::GetNacelleSelection(tag);
    Invalidate();
    return selection;
}

void CCPACSEnginePosition::RemoveNacelleSelection()
{
    generated::CPACSEnginePosition::RemoveNacelleSelection();
    Invalidate();
}

void CCPACSEnginePosition::InvalidateImpl(const boost::optional<std::string>& /*source*/) const
{
    CTiglAbstractGeometricComponent::Reset();
}

void CCPACSEnginePosition::SetSymmetryAxis(const TiglSymmetryAxis& axis)
{
    CTiglRelativelyPositionedComponent::SetSymmetryAxis(axis);
    Invalidate();
}

void CCPACSEnginePosition::SetTransformation(const CCPACSTransformation& transform)
{
    CTiglRelativelyPositionedComponent::SetTransformation(transform);
    Invalidate();
}

void CCPACSEnginePosition::SetSymmetry(const boost::optional<TiglSymmetryAxis>& value)
{
    generated::CPACSEnginePosition::SetSymmetry(value);
    Invalidate();
}

void CCPACSEnginePosition::SetEngineUID(const std::string& value)
{
    generated::CPACSEnginePosition::SetEngineUID(value);
    Invalidate();
}

PNamedShape CCPACSEnginePosition::BuildLoft() const
{
    CCPACSEngine& engine = m_uidMgr->ResolveObject<CCPACSEngine>(m_engineUID);
    const SelectedNacelle selected = SelectNacelle(engine, GetNacelleSelection());
    if (selected.IsNull()) {
        return PNamedShape();
    }

    try {
        PNamedShape localShape;
        if (selected.directPolar) {
            CTiglEngineNacelleBuilder builder(*selected.directPolar, GetUID());
            localShape = builder.BuildShape();
        }
        else if (selected.polar) {
            CTiglEngineNacelleBuilder builder(*selected.polar, GetUID());
            localShape = builder.BuildShape();
        }
        else if (selected.multiSection) {
            const CCPACSConfiguration& config = GetConfiguration();
            char* documentPath = nullptr;
            tixiGetDocumentPath(config.GetTixiDocumentHandle(), &documentPath);
            const std::string path = documentPath ? std::string(documentPath) : std::string();

            CTiglElementGeometryBuilder builder(*this,
                                                config,
                                                selected.multiSection->GetMultiSegmentShapes(),
                                                GetUID(),
                                                path);
            localShape = builder.BuildShape();
        }
        else {
            throw CTiglError("No nacelle geometry selected", TIGL_ERROR);
        }

        if (!localShape) {
            return PNamedShape();
        }

        // All builders work in local coordinates. Apply the position transform once.
        PNamedShape result = GetTransformationMatrix().Transform(localShape);
        result->SetName(GetUID());
        return result;
    }
    catch (const CTiglError& e) {
        throw CTiglError("CCPACSEnginePosition '" + GetUID() + "': unable to build nacelle for engine '" +
                             m_engineUID + "': " + e.what(),
                         TIGL_ERROR);
    }
    catch (const Standard_Failure& e) {
        throw CTiglError("CCPACSEnginePosition '" + GetUID() + "': OpenCASCADE failed while building nacelle for engine '" +
                             m_engineUID + "': " + e.GetMessageString(),
                         TIGL_ERROR);
    }
    catch (const std::exception& e) {
        throw CTiglError("CCPACSEnginePosition '" + GetUID() + "': unable to build nacelle for engine '" +
                             m_engineUID + "': " + e.what(),
                         TIGL_ERROR);
    }
}

} //namespace tigl
