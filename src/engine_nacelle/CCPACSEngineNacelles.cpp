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

#include "CCPACSEngineNacelles.h"

#include "CCPACSEngine.h"
#include "CCPACSEngineNacelleDefinition.h"

namespace tigl {

CCPACSEngineNacelles::CCPACSEngineNacelles(CCPACSEngine* parent, CTiglUIDManager* uidMgr)
    : generated::CPACSEngineNacelles(parent, uidMgr)
{
}

std::vector<std::unique_ptr<CCPACSEngineNacelleDefinition>>& CCPACSEngineNacelles::GetNacelles()
{
    InvalidateParent();
    return generated::CPACSEngineNacelles::GetNacelles();
}

CCPACSEngineNacelleDefinition& CCPACSEngineNacelles::GetNacelle(size_t index)
{
    InvalidateParent();
    return generated::CPACSEngineNacelles::GetNacelle(index);
}

CCPACSEngineNacelleDefinition& CCPACSEngineNacelles::GetNacelle(const std::string& uid)
{
    InvalidateParent();
    return generated::CPACSEngineNacelles::GetNacelle(uid);
}

CCPACSEngineNacelleDefinition& CCPACSEngineNacelles::AddNacelle()
{
    CCPACSEngineNacelleDefinition& definition = generated::CPACSEngineNacelles::AddNacelle();
    InvalidateParent();
    return definition;
}

void CCPACSEngineNacelles::RemoveNacelle(CCPACSEngineNacelleDefinition& ref)
{
    InvalidateParent();
    generated::CPACSEngineNacelles::RemoveNacelle(ref);
    InvalidateParent();
}

void CCPACSEngineNacelles::InvalidateParent() const
{
    if (m_uidMgr && m_parent) {
        m_parent->Invalidate();
    }
}

} // namespace tigl
