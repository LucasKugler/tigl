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

#include "CCPACSEngineNacelleDefinition.h"

#include "CCPACSEngine.h"
#include "CCPACSEngineNacelles.h"

namespace tigl {

CCPACSEngineNacelleDefinition::CCPACSEngineNacelleDefinition(CCPACSEngineNacelles* parent, CTiglUIDManager* uidMgr)
    : generated::CPACSEngineNacelleDefinition(parent, uidMgr)
{
}

void CCPACSEngineNacelleDefinition::SetUID(const std::string& value)
{
    generated::CPACSEngineNacelleDefinition::SetUID(value);
    InvalidateGeometry();
}

boost::optional<CCPACSEnginePolarNacelleGeometry>& CCPACSEngineNacelleDefinition::GetPolarNacelle_choice1()
{
    InvalidateGeometry();
    return generated::CPACSEngineNacelleDefinition::GetPolarNacelle_choice1();
}

boost::optional<CCPACSEngineMultiSectionNacelleGeometry>& CCPACSEngineNacelleDefinition::GetMultiSectionNacelle_choice2()
{
    InvalidateGeometry();
    return generated::CPACSEngineNacelleDefinition::GetMultiSectionNacelle_choice2();
}

CCPACSEnginePolarNacelleGeometry& CCPACSEngineNacelleDefinition::GetPolarNacelle_choice1(CreateIfNotExistsTag tag)
{
    CCPACSEnginePolarNacelleGeometry& geometry = generated::CPACSEngineNacelleDefinition::GetPolarNacelle_choice1(tag);
    InvalidateGeometry();
    return geometry;
}

void CCPACSEngineNacelleDefinition::RemovePolarNacelle_choice1()
{
    generated::CPACSEngineNacelleDefinition::RemovePolarNacelle_choice1();
    InvalidateGeometry();
}

CCPACSEngineMultiSectionNacelleGeometry& CCPACSEngineNacelleDefinition::GetMultiSectionNacelle_choice2(CreateIfNotExistsTag tag)
{
    CCPACSEngineMultiSectionNacelleGeometry& geometry = generated::CPACSEngineNacelleDefinition::GetMultiSectionNacelle_choice2(tag);
    InvalidateGeometry();
    return geometry;
}

void CCPACSEngineNacelleDefinition::RemoveMultiSectionNacelle_choice2()
{
    generated::CPACSEngineNacelleDefinition::RemoveMultiSectionNacelle_choice2();
    InvalidateGeometry();
}

void CCPACSEngineNacelleDefinition::InvalidateGeometry() const
{
    if (!m_uidMgr) {
        return;
    }

    Invalidate();
    if (m_parent && m_parent->GetParent()) {
        m_parent->GetParent()->Invalidate();
    }
}

} // namespace tigl
