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

#include "CCPACSEngine.h"

#include "CCPACSEnginePosition.h"
#include "CTiglUIDManager.h"

namespace tigl {

CCPACSEngine::CCPACSEngine(CCPACSEngines* parent, CTiglUIDManager* uidMgr)
    : generated::CPACSEngine(parent, uidMgr)
{
}

void CCPACSEngine::SetUID(const std::string& value)
{
    generated::CPACSEngine::SetUID(value);
    InvalidateGeometry();
}

boost::optional<CCPACSEngineNacelle>& CCPACSEngine::GetNacelle()
{
    InvalidateGeometry();
    return generated::CPACSEngine::GetNacelle();
}

boost::optional<CCPACSEngineNacelles>& CCPACSEngine::GetNacelles()
{
    InvalidateGeometry();
    return generated::CPACSEngine::GetNacelles();
}

boost::optional<CCPACSEngineNacelleSelection>& CCPACSEngine::GetDefaultNacelle()
{
    InvalidateGeometry();
    return generated::CPACSEngine::GetDefaultNacelle();
}

CCPACSEngineNacelle& CCPACSEngine::GetNacelle(CreateIfNotExistsTag tag)
{
    CCPACSEngineNacelle& nacelle = generated::CPACSEngine::GetNacelle(tag);
    InvalidateGeometry();
    return nacelle;
}

void CCPACSEngine::RemoveNacelle()
{
    generated::CPACSEngine::RemoveNacelle();
    InvalidateGeometry();
}

CCPACSEngineNacelles& CCPACSEngine::GetNacelles(CreateIfNotExistsTag tag)
{
    CCPACSEngineNacelles& nacelles = generated::CPACSEngine::GetNacelles(tag);
    InvalidateGeometry();
    return nacelles;
}

void CCPACSEngine::RemoveNacelles()
{
    generated::CPACSEngine::RemoveNacelles();
    InvalidateGeometry();
}

CCPACSEngineNacelleSelection& CCPACSEngine::GetDefaultNacelle(CreateIfNotExistsTag tag)
{
    CCPACSEngineNacelleSelection& selection = generated::CPACSEngine::GetDefaultNacelle(tag);
    InvalidateGeometry();
    return selection;
}

void CCPACSEngine::RemoveDefaultNacelle()
{
    generated::CPACSEngine::RemoveDefaultNacelle();
    InvalidateGeometry();
}

void CCPACSEngine::InvalidateGeometry() const
{
    if (m_uidMgr) {
        Invalidate();
    }
}

void CCPACSEngine::InvalidateImpl(const boost::optional<std::string>& source) const
{
    if (!m_uidMgr) {
        return;
    }

    // UID references can be erased when an engine or nacelle definition is
    // removed. Resolve the positions directly so replacements with the same
    // UID still invalidate their cached geometry.
    for (CCPACSEnginePosition* position : m_uidMgr->ResolveObjects<CCPACSEnginePosition>()) {
        if (position->GetEngineUID() == GetUID()) {
            position->Invalidate(source);
        }
    }
}

} // namespace tigl
