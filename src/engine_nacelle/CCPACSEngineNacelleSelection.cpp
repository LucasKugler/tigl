/*
* Copyright (C) 2026 German Aerospace Center (DLR/SC)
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

#include "CCPACSEngineNacelleSelection.h"

#include "CTiglUIDObject.h"

namespace tigl {

CCPACSEngineNacelleSelection::CCPACSEngineNacelleSelection(CCPACSEngine* parent, CTiglUIDManager* uidMgr)
    : generated::CPACSEngineNacelleSelection(parent, uidMgr)
{
}

CCPACSEngineNacelleSelection::CCPACSEngineNacelleSelection(CCPACSEnginePosition* parent, CTiglUIDManager* uidMgr)
    : generated::CPACSEngineNacelleSelection(parent, uidMgr)
{
}

void CCPACSEngineNacelleSelection::SetNacelleUID_choice1(const boost::optional<std::string>& value)
{
    generated::CPACSEngineNacelleSelection::SetNacelleUID_choice1(value);
    InvalidateParent();
}

boost::optional<CCPACSEnginePolarNacelleGeometry>& CCPACSEngineNacelleSelection::GetPolarNacelle_choice2()
{
    InvalidateParent();
    return generated::CPACSEngineNacelleSelection::GetPolarNacelle_choice2();
}

boost::optional<CCPACSEngineMultiSectionNacelleGeometry>& CCPACSEngineNacelleSelection::GetMultiSectionNacelle_choice3()
{
    InvalidateParent();
    return generated::CPACSEngineNacelleSelection::GetMultiSectionNacelle_choice3();
}

CCPACSEnginePolarNacelleGeometry& CCPACSEngineNacelleSelection::GetPolarNacelle_choice2(CreateIfNotExistsTag tag)
{
    CCPACSEnginePolarNacelleGeometry& geometry = generated::CPACSEngineNacelleSelection::GetPolarNacelle_choice2(tag);
    InvalidateParent();
    return geometry;
}

void CCPACSEngineNacelleSelection::RemovePolarNacelle_choice2()
{
    generated::CPACSEngineNacelleSelection::RemovePolarNacelle_choice2();
    InvalidateParent();
}

CCPACSEngineMultiSectionNacelleGeometry& CCPACSEngineNacelleSelection::GetMultiSectionNacelle_choice3(CreateIfNotExistsTag tag)
{
    CCPACSEngineMultiSectionNacelleGeometry& geometry = generated::CPACSEngineNacelleSelection::GetMultiSectionNacelle_choice3(tag);
    InvalidateParent();
    return geometry;
}

void CCPACSEngineNacelleSelection::RemoveMultiSectionNacelle_choice3()
{
    generated::CPACSEngineNacelleSelection::RemoveMultiSectionNacelle_choice3();
    InvalidateParent();
}

void CCPACSEngineNacelleSelection::InvalidateParent() const
{
    if (!m_uidMgr) {
        return;
    }
    if (const CTiglUIDObject* parent = GetNextUIDParent()) {
        parent->Invalidate();
    }
}

} // namespace tigl
